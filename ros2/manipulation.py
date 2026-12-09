"""Camera observations and single-arm primitives executed on the simulator thread."""
import os

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from deux_sim_io import CAMERAS
from pick_tools import OBJECTS, held_objects


def _base(sim):
    pose = sim.state.body_q.numpy()[sim.model.body_label.index("deux/base_link")]
    return pose[:3], Rotation.from_quat(pose[3:])


def _localize(sim, name, camera):
    if name not in OBJECTS or camera not in CAMERAS:
        raise ValueError("Unknown object instance or camera")
    cam = sim._camera_for(camera)
    rig = sim.make_renderer("tiled", cameras=[cam], channels=["seg", "depth"])
    try:
        frame = rig.render(sim.state)[camera]
        depth = np.asarray(frame["depth"])
        labels = sim.scene.handles.segmentation_names()
        ids = [idx for idx, label in labels.items() if label == name]
        y, x = np.nonzero(np.isin(frame["seg"], ids) & np.isfinite(depth) & (depth > cam.near))
        if not len(x):
            raise ValueError(f"{name} is not visible in {camera}")
        rays = np.stack((x + .5, y + .5, np.ones_like(x)))
        cloud = (np.linalg.solve(cam.intrinsics, rays) * depth[y, x]).T
        pose = cam.pose_on_body(sim.state.body_q.numpy())
        world = pose[:3, :3] @ np.median(cloud, axis=0) + pose[:3, 3]
        origin, rotation = _base(sim)
        xyz = rotation.inv().apply(world - origin)
        return dict(position=dict(zip("xyz", xyz.tolist())), pixels=len(x))
    finally:
        rig.close()


def _arm_names(side):
    return [f"arm_{side[0]}_joint{i}" for i in range(1, 8)]


def _target(spec):
    pos = np.array([spec["position"][k] for k in "xyz"])
    quat = np.array([spec["orientation"][k] for k in "xyzw"])
    if not np.isfinite(pos).all() or not np.isclose(np.linalg.norm(quat), 1., atol=1e-3):
        raise ValueError("Expected finite base_link position and unit xyzw quaternion")
    return pos, Rotation.from_quat(quat)


def _check_path(live, side, positions):
    """Check the actual colliders, including objects moving rigidly with the hand."""
    solver = live.sim.pipeline.solver
    model = solver.mj_model
    data = mujoco.MjData(model)
    solver._update_mjc_data(data, live.sim.model, live.sim.state)
    mujoco.mj_kinematics(model, data)
    indices = [model.joint("deux_" + name).qposadr[0] for name in _arm_names(side)]
    wrist = data.body(f"deux_{side}_arm_hand")
    rotation = Rotation.from_matrix(wrist.xmat.reshape(3, 3))
    held = {}
    for name in held_objects(live, side):
        body = data.body(name)
        offset = rotation.inv().apply(body.xpos - wrist.xpos)
        relative = rotation.inv() * Rotation.from_matrix(body.xmat.reshape(3, 3))
        adr = model.jnt_qposadr[model.body_jntadr[body.id]]
        held[name] = (adr, offset, relative)
    names = [model.body(i).name for i in model.geom_bodyid]
    prefix = (f"deux_{side}_arm_", f"deux_{side}_hand_")
    moving = {name for name in names if name.startswith(prefix)} | held.keys()

    def check(q):
        data.qpos[indices] = q
        mujoco.mj_kinematics(model, data)
        if held:
            rot = Rotation.from_matrix(wrist.xmat.reshape(3, 3))
            for adr, offset, relative in held.values():
                data.qpos[adr:adr+3] = wrist.xpos + rot.apply(offset)
                data.qpos[adr+3:adr+7] = (rot * relative).as_quat(scalar_first=True)
            mujoco.mj_kinematics(model, data)
        mujoco.mj_comPos(model, data)
        mujoco.mj_collision(model, data)
        for contact in data.contact:
            a, b = (names[i] for i in contact.geom)
            if contact.dist > 0 or not (a in moving or b in moving):
                continue
            if ((a in held and b.startswith(f"deux_{side}_hand_")) or
                    (b in held and a.startswith(f"deux_{side}_hand_"))):
                continue
            raise ValueError(f"Path collision: {a} and {b}")

    check(positions[0])
    for start, end in zip(positions, positions[1:]):
        count = max(1, int(np.ceil(np.max(abs(end - start)) / .02)))
        for i in range(1, count + 1):
            check(start + (end - start) * (i / count))


def _trajectory(live, side, traj, target=None):
    sim = live.sim
    panel = live.session.arms[side]
    ik = panel.ik
    pts = traj["points"]
    header = traj.get("header", {})
    stamp = header.get("stamp", {})
    if header.get("frame_id", "") not in ("", "base_link") or any(stamp.values()):
        raise ValueError("Only relative trajectories in base_link are supported")
    if traj["joint_names"] != _arm_names(side) or not 2 <= len(pts) <= 1000:
        raise ValueError("Expected 2..1000 waypoints in the selected arm's joint order")
    if any(p.get(k) for p in pts for k in ("velocities", "accelerations", "effort")):
        raise ValueError("Expected position-only trajectory")
    q = np.array([p["positions"] for p in pts])
    durations = [p["time_from_start"] for p in pts]
    if any(d["sec"] < 0 or d["nanosec"] >= 10**9 for d in durations):
        raise ValueError("Waypoint times must be normalized, nonnegative durations")
    t = np.array([d["sec"] + d["nanosec"] * 1e-9 for d in durations])
    dofs = ik.arm_dofs
    lo = sim.model.joint_limit_lower.numpy()[dofs]
    hi = sim.model.joint_limit_upper.numpy()[dofs]
    if (q.shape != (len(t), 7) or not np.isfinite(q).all() or
            np.any(q < lo - 1e-5) or np.any(q > hi + 1e-5) or
            t[0] != 0 or t[-1] > 120 or np.any(np.diff(t) <= 0) or
            np.any(abs(np.diff(q, axis=0)) > np.diff(t)[:, None] * 1.01)):
        raise ValueError("Invalid joint limits, timing or speed (maximum 1 rad/s)")

    def measured():
        return sim.state.joint_q.numpy()[ik.arm_coords]

    if max(abs(measured() - q[0])) > .05:
        raise ValueError("Stale trajectory start; replan")

    _check_path(live, side, q)

    def run():
        prior = panel.suspended
        panel.suspended = True
        ctrl = sim.pipeline.control.joint_target_q
        start = sim.time
        try:
            while sim.time - start < t[-1] + 2:
                elapsed = sim.time - start
                u = ctrl.numpy()
                u[dofs] = [np.interp(elapsed, t, column) for column in q.T]
                ctrl.assign(u)
                yield
                if elapsed >= t[-1] and max(abs(measured() - q[-1])) <= .035:
                    if target is None:
                        return
                    pos, rot = _target(target)
                    origin, base = _base(sim)
                    wrist = sim.state.body_q.numpy()[sim.model.body_label.index("deux/"+side+"_arm_hand")]
                    if (np.linalg.norm(wrist[:3] - origin - base.apply(pos)) <= .01 and
                            ((base * rot).inv() * Rotation.from_quat(wrist[3:])).magnitude() <= .06):
                        return
            raise RuntimeError("Arm did not reach the requested target")
        finally:
            panel.aim(*ik.ee_pose(sim.state), moving=False)
            panel.suspended = prior
    return run()


def _close(live, side):
    panel = live.session.arms[side]
    if panel.suspended or panel.gripper is None:
        raise ValueError("Hand controller unavailable")
    panel.grip_request = 1.
    for _ in range(int(live.sim.pipeline.control_hz * 2)):
        yield
        q = live.sim.state.joint_q.numpy()[panel.gripper.coords]
        if (np.max(abs(q - panel.gripper.closed_q)) < .10 or
                (panel.gripper.command == 1. and live.ns["hand_contacts"](live.sim)[side])):
            return
    raise RuntimeError("Finger joints did not close or contact an object")


def dispatch(live, action, args):
    if action == "localize_object":
        return _localize(live.sim, args["object"], args["camera"] or "right_wrist_rgb")
    side = args["side"]
    if side not in ("left", "right"):
        raise ValueError("Expected left or right")
    if live.script:
        raise ValueError("Executor busy")
    if action in ("solve_ik", "plan_motion", "move_to_pose"):
        from curobo_planner import plan
        pos, rot = _target(args["target"])
        origin, base = _base(live.sim)
        goal = (origin + base.apply(pos), base * rot)
        if action == "solve_ik":
            return plan(live, side, _arm_names(side), goal, ik_only=True)
        traj = plan(live, side, _arm_names(side), goal)
        if action == "plan_motion":
            _check_path(live, side, np.array([p["positions"] for p in traj["points"]]))
            return dict(trajectory=traj)
        routine = _trajectory(live, side, traj, args["target"])
    elif action == "execute_trajectory":
        routine = _trajectory(live, side, args["trajectory"])
    elif action == "close_gripper":
        routine = _close(live, side)
    else:
        raise ValueError("Unknown tool")
    serial = live.start_script(routine, name=f"{action}/{side}", drives_page=True)
    return dict(pid=os.getpid(), serial=serial)

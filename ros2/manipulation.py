"""Camera observations and single-arm primitives executed on the simulator thread."""
import os

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from deux_sim_io import CAMERAS
from pick_tools import held_objects


def _base(sim):
    pose = sim.state.body_q.numpy()[sim.model.body_label.index("deux/base_link")]
    return pose[:3], Rotation.from_quat(pose[3:])


def _localize(sim, name, camera, objects):
    if name not in objects or camera not in CAMERAS:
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
    if (pos.shape != (3,) or quat.shape != (4,) or not np.isfinite(pos).all()
            or not np.isclose(np.linalg.norm(quat), 1., atol=1e-3)):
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


def trajectory_points(side, traj):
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
    if any(type(d["sec"]) is not int or type(d["nanosec"]) is not int
           or d["sec"] < 0 or not 0 <= d["nanosec"] < 10**9 for d in durations):
        raise ValueError("Waypoint times must be normalized, nonnegative durations")
    t = np.array([d["sec"] + d["nanosec"] * 1e-9 for d in durations])
    if (q.shape != (len(t), 7) or not np.isfinite(q).all() or
            t[0] != 0 or t[-1] > 120 or np.any(np.diff(t) <= 0) or
            np.any(abs(np.diff(q, axis=0)) > np.diff(t)[:, None] * 1.01)):
        raise ValueError("Invalid joint limits, timing or speed (maximum 1 rad/s)")

    return q, t


def _trajectory(live, side, traj, target=None):
    sim = live.sim
    panel = live.session.arms[side]
    ik = panel.ik
    q, t = trajectory_points(side, traj)
    dofs = ik.arm_dofs
    lo = sim.model.joint_limit_lower.numpy()[dofs]
    hi = sim.model.joint_limit_upper.numpy()[dofs]
    if np.any(q < lo - 1e-5) or np.any(q > hi + 1e-5):
        raise ValueError("Invalid joint limits")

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


def _observe_shelf(live):
    from shelf_perception import ShelfTracker

    episode = (live.generation, live.resets)
    cached = live.ns.get("_tool_shelf_tracker")
    if cached is None or cached[0] != episode:
        cached = live.ns["_tool_shelf_tracker"] = (episode, ShelfTracker())
    positions = cached[1].observe(live.sim, live.ns["origin"][2] + live.ns["height"])
    return dict(sim_time=float(live.sim.time), track_ids=list(positions),
                kinds=[name.split("_")[0] for name in positions],
                positions=[dict(zip("xyz", xyz.tolist())) for xyz in positions.values()])


def _primitive(live, action, args):
    from cafe_navigation import drive_to
    from motion_primitives import Motion

    side = args.get("side", "left")
    if side not in ("left", "right"):
        raise ValueError("Expected left or right")
    sim = live.sim
    with Motion(sim, live.session, side) as motion:
        if action == "navigate_to":
            goal = np.array([args[k] for k in ("x", "y", "yaw")])
            origin = live.ns["origin"]
            yield from drive_to(motion, origin, live.ns["costmap"], goal)
            pose = motion.measured(motion.axes[:3])
            pose[:2] += origin[:2]
            return dict(measured=pose.tolist())
        if action == "set_gripper":
            close = args["close"]
            if type(close) is not bool:
                raise ValueError("Expected boolean close")
            panel = motion.panel
            targets = panel.gripper.closed_q if close else panel.gripper.open_q
            yield from motion.move(motion.fingers, targets, .65)
            panel.grip_request = float(close)
            for _ in range(round(motion.hz)):
                measured = motion.measured(motion.fingers)
                contacts = live.ns["hand_contacts"](sim)[side]
                if np.max(abs(measured-targets)) <= .10 or (close and contacts):
                    return dict(measured=measured.tolist(), contacts=contacts)
                yield
            raise RuntimeError("Hand did not reach requested posture")
        seconds = args["seconds"]
        if not 0 < seconds <= 120:
            raise ValueError("Expected duration in (0,120] seconds")
        if action == "move_wrist":
            pos, rotation = _target(args["target"])
            origin, base = _base(sim)
            world = origin + base.apply(pos)
            yield from motion.move_wrist(world, (base * rotation).as_matrix(), seconds)
            xyz, matrix = motion.wrist_pose()
            origin, base = _base(sim)
            xyz = base.inv().apply(xyz-origin)
            quat = (base.inv()*Rotation.from_matrix(matrix)).as_quat()
            return dict(measured=dict(position=dict(zip("xyz", xyz.tolist())),
                                      orientation=dict(zip("xyzw", quat.tolist()))))
        names = args["joint_names"]
        allowed = dict(zip(_arm_names(side), motion.arm))
        allowed["lift_joint"] = motion.axes[3]
        if not names or any(n not in allowed for n in names):
            raise ValueError("Expected selected arm joint names or lift_joint")
        indices = np.array([allowed[n] for n in names])
        yield from motion.move(indices, args["positions"], seconds, tolerance=.035)
        return dict(measured=motion.measured(indices).tolist())


PRIMITIVES = ("navigate_to", "move_wrist", "move_joints", "set_gripper")


def motion_routine(live, action, args):
    if action in PRIMITIVES:
        return _primitive(live, action, args)
    side = args["side"]
    if side not in ("left", "right"):
        raise ValueError("Expected left or right")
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
    return routine


def dispatch(live, action, args):
    from skill_runtime import execute
    if action == "observe_shelf":
        return _observe_shelf(live)
    if action == "localize_object":
        return _localize(live.sim, args["object"], args["camera"] or "right_wrist_rgb", live.ns["kinds"])
    if live.script or (action in PRIMITIVES and live.run_budget):
        raise ValueError("Executor busy")
    routine = motion_routine(live, action, args)
    if action in ("solve_ik", "plan_motion"):
        return routine
    name = action if action in PRIMITIVES else f"{action}/{args['side']}"
    serial = live.start_script(execute(routine), name=name, drives_page=True)
    return dict(pid=os.getpid(), serial=serial)

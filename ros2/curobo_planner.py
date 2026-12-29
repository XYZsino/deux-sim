"""cuRoboV2-Fast pose planning in the moving lift frame of the café simulator."""
from pathlib import Path
from tempfile import TemporaryDirectory
from xml.etree import ElementTree as ET

import mujoco
import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation
from pick_tools import held_objects

ROOT = Path(__file__).resolve().parents[1]


def _arm_config(side, names, directory, spheres, exclude_wrist, *, source=None, velocity=.8):
    source = ET.parse(source if source is not None else ROOT / "run/mobile_deux.urdf")
    links = ["lift", *(f"{side}_arm_{i}" for i in range(1, 8)), f"{side}_arm_hand"]
    robot = ET.Element("robot", name="deux_arm")
    for link in source.findall("link"):
        if link.get("name") in links:
            for part in link.findall("visual") + link.findall("collision"):
                link.remove(part)
            robot.append(link)
    for joint in source.findall("joint"):
        if joint.find("child").get("link") in links[1:]:
            limit = joint.find("limit")
            if limit is not None:
                limit.set("velocity", str(min(velocity, float(limit.get("velocity")))))
            robot.append(joint)
    urdf = Path(directory) / "arm.urdf"
    ET.ElementTree(robot).write(urdf)
    ignores = {link: [links[i+1]] for i, link in enumerate(links[:-1]) if link in spheres}
    # Link seven and the palm form one fixed assembly connected to link six.
    ignores[links[-3]].append(links[-1])
    # DEUX's convex wrist housings overlap at home; honor this specific simulator exclusion.
    if exclude_wrist:
        ignores[links[5]].append(links[7])
    return {"robot_cfg": {"load_dynamics": True, "kinematics": dict(
        urdf_path=str(urdf), base_link="lift", tool_frames=[links[-1]],
        collision_link_names=list(spheres), collision_spheres=spheres,
        self_collision_ignore=ignores, self_collision_buffer={},
        cspace=dict(joint_names=names, default_joint_position=[0., 0., 0., 1.5 if side=="left" else -1.5, 0., 0., 0.],
                    null_space_weight=[1.]*7, cspace_distance_weight=[1.]*7,
                    max_acceleration=3., max_jerk=30.))}}


def _mesh_spheres(model, geom):
    """Fit interior spheres to the convex collider; MuJoCo checks the full mesh afterward."""
    mesh = model.geom_dataid[geom]
    first = model.mesh_vertadr[mesh]
    vertices = model.mesh_vert[first:first + model.mesh_vertnum[mesh]]
    faces = ConvexHull(vertices).equations
    axes = [np.linspace(low, high, 9)[1:-1] for low, high in zip(vertices.min(0), vertices.max(0))]
    points = np.stack(np.meshgrid(*axes), axis=-1).reshape(-1, 3)
    radii = -(points @ faces[:, :3].T + faces[:, 3]).max(axis=1)
    spheres = []
    for i in np.argsort(-radii):
        radius = radii[i]
        if radius <= 0:
            break
        if all(np.linalg.norm(points[i] - center) > r * .65 for center, r in spheres):
            spheres.append((points[i], radius))
        if len(spheres) == 16:
            break
    if not spheres:
        raise ValueError("Empty robot collision mesh")
    return spheres


def wrist_inertia(model, data, wrist, ids):
    wrist_inv = Rotation.from_matrix(wrist.xmat.reshape(3, 3)).inv()
    masses = model.body_mass[ids]
    centers = wrist_inv.apply(data.xipos[ids] - wrist.xpos)
    com = np.average(centers, axis=0, weights=masses)
    inertia = np.zeros((3, 3))
    for i, offset in zip(ids, centers - com):
        axes = wrist_inv.as_matrix() @ data.ximat[i].reshape(3, 3)
        inertia += (axes * model.body_inertia[i]) @ axes.T
        inertia += model.body_mass[i] * (np.eye(3) * (offset @ offset) - np.outer(offset, offset))
    return float(masses.sum()), com, inertia[[0,1,2,0,0,1], [0,1,2,1,2,2]]


def _scene(live, side):
    sim = live.sim
    solver = sim.pipeline.solver
    m = solver.mj_model
    data = mujoco.MjData(m)
    solver._update_mjc_data(data, sim.model, sim.state)
    mujoco.mj_kinematics(m, data)
    lift = data.body("deux_lift")
    wrist = data.body(f"deux_{side}_arm_hand")
    lift_inv = Rotation.from_matrix(lift.xmat.reshape(3, 3)).inv()
    wrist_inv = Rotation.from_matrix(wrist.xmat.reshape(3, 3)).inv()
    touching = held_objects(live, side)
    # The arm-only URDF ends at the wrist. Aggregate locked fingers and payload in that frame.
    ids = [i for i in range(m.nbody) if m.body(i).name.startswith(f"deux_{side}_hand_")
           or m.body(i).name in touching or i == wrist.id]
    inertial = wrist_inertia(m, data, wrist, ids)
    boxes, hand, arm = [], [], {}
    if not hasattr(sim, "_deux_mesh_spheres"):
        sim._deux_mesh_spheres = {}
    for i in range(m.ngeom):
        if not (m.geom_contype[i] or m.geom_conaffinity[i]):
            continue
        body = m.body(m.geom_bodyid[i]).name
        orientation = Rotation.from_matrix(data.geom_xmat[i].reshape(3, 3))
        offset, half = m.geom_aabb[i].reshape(2, 3)
        if m.geom_type[i] == mujoco.mjtGeom.mjGEOM_PLANE:
            offset, half = [0, 0, -.05], np.array([100., 100., .05])
        center = data.geom_xpos[i] + orientation.apply(offset)
        if body == "deux_lift" or body.startswith((f"deux_{side}_hand_", f"deux_{side}_arm_")):
            if i not in sim._deux_mesh_spheres:
                sim._deux_mesh_spheres[i] = _mesh_spheres(m, i)
            for local, radius in sim._deux_mesh_spheres[i]:
                world = data.geom_xpos[i] + orientation.apply(local)
                if body.startswith(f"deux_{side}_hand_"):
                    hand.append([*wrist_inv.apply(world - wrist.xpos), radius])
                else:
                    link = data.body(body)
                    point = link.xmat.reshape(3, 3).T @ (world - link.xpos)
                    arm.setdefault(body.removeprefix("deux_"), []).append(dict(center=point.tolist(), radius=radius))
        elif body in touching:
            hand.append([*wrist_inv.apply(center - wrist.xpos), np.linalg.norm(half)])
        else:
            xyz = lift_inv.apply(center - lift.xpos)
            quat = (lift_inv * orientation).as_quat(scalar_first=True)
            boxes.append(dict(name=f"geom_{i}", pose=[*xyz, *quat], dims=(2 * half).tolist()))
    arm[f"{side}_arm_hand"] = [dict(center=row[:3], radius=row[3]) for row in hand]
    return boxes, arm, hand, inertial, lift.xpos.copy(), lift_inv


def snapshot(live, side):
    """Only copies and lift-frame geometry cross the process boundary."""
    boxes, arm, hand, inertial, origin, lift_inv = _scene(live, side)
    model = live.sim.pipeline.solver.mj_model
    a, b = sorted(model.body(f"deux_{side}_arm_{i}").id for i in (5, 7))
    exclude = ((a << 16) + b) in model.exclude_signature
    q = live.sim.state.joint_q.numpy()[live.session.arms[side].ik.arm_coords].copy()
    return boxes, arm, hand, inertial, origin, lift_inv, exclude, q


def initialize(side, names, snapshot):
    from curobo.motion_planner import MotionPlanner, MotionPlannerCfg
    from curobo.scene import Cuboid, Scene

    boxes, spheres, _, _, _, _, exclude, _ = snapshot
    with TemporaryDirectory() as directory:
        robot = _arm_config(side, names, directory, spheres, exclude)
        scene = Scene(cuboid=[Cuboid(**box) for box in boxes])
        cfg = MotionPlannerCfg.create(robot=robot, scene_model=scene, collision_cache={"obb": 128},
            graph_planner_algorithm="rrt", always_run_trajopt=True, interpolation_dt=.02,
            position_tolerance=.003, orientation_tolerance=.03, num_ik_seeds=16, num_trajopt_seeds=4)
        planner = MotionPlanner(cfg)
    if not planner.warmup(num_warmup_iterations=1):
        raise RuntimeError("cuRobo warm-up failed")
    return planner


def plan(planner, side, names, snapshot, target_world, ik_only):
    from curobo.scene import Cuboid, Scene
    from curobo.types import GoalToolPose, JointState, Pose

    boxes, _, hand, inertial, origin, lift_inv, _, q = snapshot
    scene = Scene(cuboid=[Cuboid(**box) for box in boxes])
    planner.update_world(scene)
    frame = f"{side}_arm_hand"
    params = planner.kinematics.config.kinematics_config
    # The lift is the planning root: check arm–lift self collision, skip fixed lift–world pairs.
    params.set_link_collision_mask("lift", 0)
    params.update_link_spheres(frame, params.link_spheres.new_tensor(hand))
    mass, com, inertia = inertial
    tensor = params.link_spheres.new_tensor
    planner.update_link_inertial(frame, mass, tensor(com), tensor(inertia))
    if list(planner.joint_names) != names:
        raise ValueError("Planner joint order differs from the simulator")
    start = JointState.from_position(planner.default_joint_state.position.new_tensor(q[None]), joint_names=names)
    pos, rot = target_world
    target = Pose.from_list([*lift_inv.apply(pos-origin), *(lift_inv*rot).as_quat(scalar_first=True)])
    goal = GoalToolPose.from_poses({frame: target})
    if ik_only:
        result = planner.ik_solver.solve_pose(goal, current_state=start)
        if not result.success.any().item():
            raise ValueError("No feasible IK solution")
        return dict(joints=result.js_solution.position.reshape(-1, 7)[0].tolist())
    result = planner.plan_pose(goal, start, max_attempts=3, enable_graph_attempt=1)
    if result is None or not result.success.any().item():
        raise ValueError("No collision-free wrist trajectory found")
    dense = result.get_interpolated_plan()
    positions = dense.position.reshape(-1, 7).detach().cpu().numpy()
    dt = float(dense.dt.flatten()[0])
    if (not np.isfinite(dt) or dt <= 0 or not 2 <= len(positions) <= 1000
            or not np.isfinite(positions).all() or np.max(abs(np.diff(positions, axis=0))) > dt * 1.01):
        raise ValueError("Invalid interpolated plan")
    points = []
    for i, row in enumerate(positions):
        sec, nanosec = divmod(round(i * dt * 1e9), 10**9)
        points.append(dict(positions=row.tolist(), time_from_start=dict(sec=sec, nanosec=nanosec)))
    return dict(joint_names=names, points=points)

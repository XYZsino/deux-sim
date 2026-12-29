"""GPU B-spline optimization for DEUX tray arm motions."""
import atexit
from collections import Counter
from functools import lru_cache
import logging
from pathlib import Path
from tempfile import TemporaryDirectory
from time import perf_counter
from weakref import ref

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from ros2.curobo_planner import _arm_config, _mesh_spheres, wrist_inertia

URDF = Path(__file__).resolve().parent / "run/fixed_deux.urdf"
WRIST = "right_arm_hand"
LOG = logging.getLogger(__name__)


def _close_planner(reference):
    if (planner := reference()) is not None:
        planner.destroy()


def tray_contacts(model, target, payload):
    bodies = [model.body(i).name for i in model.geom_bodyid]
    geoms = [model.geom(i).name for i in range(model.ngeom)]
    arm = np.array([b.startswith(("deux_right_arm_", "deux_right_hand_")) for b in bodies])
    fingers = np.array([b.startswith("deux_right_hand_") for b in bodies])
    fixture = np.array([g.startswith(("tray_", "bakery_box_")) for g in geoms])
    floor = np.array([g.startswith(("tray_floor", "bakery_box_floor")) for g in geoms])
    packages = np.array([b.startswith(("bread_", "mochi_")) for b in bodies])
    intended = np.array([b == target for b in bodies])
    carried = np.array([b == payload for b in bodies])
    forbidden = arm[:, None] & (fixture | packages)[None, :]
    forbidden &= ~(fingers[:, None] & intended[None, :])
    forbidden |= carried[:, None] & ((fixture & ~floor) | (packages & ~carried))[None, :]
    forbidden |= forbidden.T

    def blocked(data):
        pairs = data.contact.geom
        failures = np.flatnonzero(forbidden[pairs[:, 0], pairs[:, 1]] & (data.contact.dist < -.001))
        if failures.size:
            return tuple(f"{bodies[i]}/{geoms[i]}" for i in pairs[failures[0]])
        return None

    return blocked


@lru_cache(maxsize=1)
def planner_for(model, names, grid_spec=None):
    from curobo.motion_planner import MotionPlanner, MotionPlannerCfg
    from curobo.scene import Scene

    spheres = {}
    meshes = {}
    fingers = []
    package_geoms = Counter()
    for i in range(model.ngeom):
        body = model.body(model.geom_bodyid[i]).name
        if not (model.geom_contype[i] or model.geom_conaffinity[i]):
            continue
        if body.startswith(("bread_", "mochi_")):
            package_geoms[body] += 1
        if not (body == "deux_lift" or body.startswith(("deux_right_arm_", "deux_right_hand_"))):
            continue
        if model.geom_type[i] != mujoco.mjtGeom.mjGEOM_MESH:
            continue
        fit = _mesh_spheres(model, i)
        meshes[i] = np.asarray([[*point, radius] for point, radius in fit])
        if body.startswith("deux_right_hand_"):
            fingers.append(i)
            continue
        rotation = Rotation.from_quat(model.geom_quat[i], scalar_first=True)
        centers = model.geom_pos[i] + rotation.apply(meshes[i][:, :3])
        spheres.setdefault(body.removeprefix("deux_"), []).extend(
            dict(center=center.tolist(), radius=float(radius)) for center, radius in zip(centers, meshes[i][:, 3])
        )
    payload_capacity = 4*max(package_geoms.values(), default=0)
    spheres[WRIST] = [dict(center=[0., 0., 0.], radius=.001)
                      for _ in range(sum(len(meshes[i]) for i in fingers) + payload_capacity)]
    a, b = sorted(model.body(f"deux_right_arm_{i}").id for i in (5, 7))
    exclude = ((a << 16) + b) in model.exclude_signature
    cache = {"obb": 96}
    if grid_spec is not None:
        dims, size = grid_spec
        cache["voxel"] = dict(dims=list(dims), voxel_size=size)
    with TemporaryDirectory() as directory:
        robot = _arm_config("right", list(names), directory, spheres, exclude, source=URDF, velocity=1.15)
        cfg = MotionPlannerCfg.create(robot=robot, scene_model=Scene(), collision_cache=cache,
                                      trajopt_transition_model="trajopt/transition_bspline_trajopt.yml",
                                      graph_planner_algorithm="rrt", always_run_trajopt=True,
                                      # Mixed waypoint and TimeOpt calls invalidate captures on the GB10 runtime.
                                      use_cuda_graph=False,
                                      interpolation_dt=.02, position_tolerance=.003, orientation_tolerance=.035,
                                      num_ik_seeds=8, num_trajopt_seeds=2)
        planner = MotionPlanner(cfg)
    atexit.register(_close_planner, ref(planner))
    planner.kinematics.config.kinematics_config.set_link_collision_mask("lift", 0)
    return planner, meshes, fingers, payload_capacity


def optimize(motion, reference, *, follow=False, retime=False, coarse_scene=True, graph=False):
    from curobo.scene import Cuboid, Scene
    from curobo.types import GoalToolPose, JointState, Pose

    model, data = motion.model, motion.data
    started = perf_counter()
    names = tuple(model.joint(i).name.removeprefix("deux_") for i in motion.joint_ids[motion.arm])
    grid = getattr(motion.sim, "depth_grid", None)
    grid_spec = (tuple(grid.dims), grid.voxel_size) if grid is not None else None
    planner, meshes, fingers, payload_capacity = planner_for(model, names, grid_spec)
    if tuple(planner.joint_names) != names:
        raise RuntimeError("cuRobo joint order differs from the tray simulator")
    lift = data.body("deux_lift")
    lift_inv = Rotation.from_quat(lift.xquat, scalar_first=True).inv()
    wrist = data.body("deux_right_arm_hand")
    wrist_inv = Rotation.from_quat(wrist.xquat, scalar_first=True).inv()
    target = getattr(motion, "interaction_target", None)
    payload = getattr(motion, "payload", None)
    boxes, payload_points = [], []
    for i in range(model.ngeom):
        if not (model.geom_contype[i] or model.geom_conaffinity[i]):
            continue
        body = model.body(model.geom_bodyid[i]).name
        geom = model.geom(i).name
        if body != payload and (body == target or not body.startswith(("bread_", "mochi_"))
                                and not geom.startswith(("tray_", "bakery_box_"))):
            continue
        orientation = Rotation.from_matrix(data.geom_xmat[i].reshape(3, 3))
        offset, half = model.geom_aabb[i].reshape(2, 3)
        center = data.geom_xpos[i] + orientation.apply(offset)
        if body == payload:
            spacing = np.max(half)
            axis = int(np.argmax(half))
            radius = np.linalg.norm(np.delete(half, axis))
            for position in np.linspace(-max(0., spacing-radius/2), max(0., spacing-radius/2), 4):
                point = center + orientation.as_matrix()[:, axis]*position
                payload_points.append([*wrist_inv.apply(point-wrist.xpos), radius])
        elif not geom.startswith(("tray_floor", "bakery_box_floor")):
            boxes.append(Cuboid(name=geom, dims=(2*half).tolist(),
                               pose=[*lift_inv.apply(center-lift.xpos),
                                     *(lift_inv*orientation).as_quat(scalar_first=True)]))
    # Only the conservative boxes may be relaxed on retry. Never drop observed obstacles.
    planner.update_world(Scene(cuboid=boxes if coarse_scene else [], voxel=[grid] if grid is not None else []))
    params = planner.kinematics.config.kinematics_config
    tensor = params.link_spheres.new_tensor
    hand = []
    for i in fingers:
        fit = meshes[i]
        centers = data.geom_xpos[i] + fit[:, :3] @ data.geom_xmat[i].reshape(3, 3).T
        hand.extend(np.column_stack((wrist_inv.apply(centers-wrist.xpos), fit[:, 3])).tolist())
    if len(payload_points) > payload_capacity:
        raise RuntimeError("Tray payload exceeds the planner's sphere capacity")
    hand.extend(payload_points)
    hand.extend([[0., 0., 0., -1.]] * (payload_capacity-len(payload_points)))
    params.update_link_spheres(WRIST, tensor(hand))
    ids = [i for i in range(model.nbody) if i == wrist.id or model.body(i).name == payload
           or model.body(i).name.startswith("deux_right_hand_")]
    mass, com, inertia = wrist_inertia(model, data, wrist, ids)
    planner.update_link_inertial(WRIST, mass, tensor(com), tensor(inertia))
    q = motion.measured(motion.arm)
    start = JointState.from_position(tensor(q[None]), joint_names=list(names))
    end = reference(1.)
    goal = JointState.from_position(tensor(end[None]), joint_names=list(names))
    if graph:
        point, rotation = motion.pose(end)
        pose = Pose.from_list([*lift_inv.apply(point-lift.xpos),
                               *(lift_inv*rotation).as_quat(scalar_first=True)])
        result = planner.plan_pose(GoalToolPose.from_poses({WRIST: pose}), start,
                                   max_attempts=2, enable_graph_attempt=0)
        print(f"[packing] RRT calls={planner.last_graph_calls} path_found={planner.last_graph_success}", flush=True)
        if result is None or not result.success.any().item():
            raise RuntimeError("cuRobo IK + RRT + TrajOpt found no collision-free wrist path")
    elif follow and not retime:
        samples = reference(np.linspace(0., 1., 9)[1:])
        poses = [motion.pose(arm) for arm in samples]
        waypoints = GoalToolPose(
            [WRIST], tensor(np.array([lift_inv.apply(point-lift.xpos) for point, _ in poses]))[None, :, None, None],
            tensor(np.array([(lift_inv*rot).as_quat(scalar_first=True) for _, rot in poses]))[None, :, None, None])
        result = planner.plan_pose_waypoints(waypoints, start, path_tolerance=(.012, .10),
                                             final_tolerance=(.003, .035), max_attempts=1, outer_iterations=1)
    else:
        solver = planner.trajopt_solver
        fitter = planner.graph_seed_fitter
        count = solver.config.num_seeds
        samples = reference(np.linspace(0., 1., fitter.config.rollout_horizon))
        seed = fitter.fit(tensor(samples[None]).repeat(count, 1, 1),
                          JointState.from_position(tensor(q[None]).repeat(count, 1), joint_names=list(names)),
                          goal.position.repeat(count, 1))
        if retime:
            result = solver.evaluate_cspace_seed(goal, start, seed[None])
        else:
            result = solver.solve_cspace(goal, start, seed_traj=seed[None])
    if result is None or not result.success.any().item():
        if coarse_scene and boxes:
            # Contact poses can intersect conservative boxes. The caller checks the native meshes.
            return optimize(motion, reference, follow=follow, retime=retime, coarse_scene=False)
        raise RuntimeError(f"cuRobo could not optimize the {'Cartesian waypoints' if follow else 'joint motion'}"
                           f" for {motion.interaction_target or 'the empty hand'}")
    dense = result.get_interpolated_plan()
    positions = dense.position.reshape(-1, len(names)).detach().cpu().numpy()
    dt = float(dense.dt.reshape(-1)[0])
    if (not np.isfinite(dt) or dt <= 0 or not 2 <= len(positions) <= 2000
            or not np.isfinite(positions).all() or np.max(np.abs(positions[0]-q)) > .025):
        raise RuntimeError("cuRobo returned an invalid trajectory")
    LOG.info("cuRobo %s for %s: %.2f s trajectory planned in %.2f s",
             "TimeOpt" if retime else "B-spline TrajOpt", target or "empty hand",
             (len(positions)-1)*dt, perf_counter()-started)
    return positions, dt

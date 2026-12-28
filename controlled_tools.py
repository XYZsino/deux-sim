"""Planner-facing tools that keep base motion separate from grasping.

Look (build the planner's context; no motion):
    scan_object        shelf items the head camera sees, in world and robot-base coordinates
    get_hand_state     per hand: holding (what) / empty / dropped
    get_grasp_options  per hand: free? reachable from here? where to stand if not?
    select_object      the item of a kind at a planned world spot; per hand, is it inside the demo spread?
Act (skills a plan calls; play as routines):
    move_to            move by dx forward / dy left (m, robot frame) and raise/lower the lift by dz
    fold_arms          fold the free arms out of the head camera's view (holding arms stay put)
    pick               primitive grasp from where the base stands, with a chosen hand
    place              lower and release the held item where the hand already is (untested)

`pick` does not move the base, so the planner (not the skill) decides between move_to, switching
hands, or picking where it stands. The VLA grasp is the `pick_vla` plan skill (run_gr00t.live_pick).

Perception uses robot-side signals only: objects from the head RGB-D camera, hand state from grasp
memory + finger encoders. Sim contact truth remains only as the motion safety net in pick (and in
the untested place).

Live use (scene file names are in scope):
    ./ctl eval "from controlled_tools import *; scan_object(sim, delivery_context, session)"
    ./ctl eval "from controlled_tools import *; get_grasp_options(sim, session, delivery_context, 'cola')"
Motion tools must be played as routines (`ctl eval` alone does not step physics):
    ./ctl eval "from controlled_tools import *; routines['p'] = lambda sim, session: pick(sim, session, delivery_context, 'right', 'cola')"
    ./ctl play p --wait
"""
from functools import lru_cache

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from motion_primitives import Motion, solve_wrist_ik
from primitive_pick import CALIBRATION, _lift_arm
from pick_tools import HeldGripper

HANDS = ("left", "right")


def _base_pose(sim, context):
    """World (x, y, yaw) of the mobile base from its planar joints."""
    model, data = sim.pipeline.solver.mj_model, sim.pipeline.solver.mj_data
    q = [data.qpos[model.joint("deux_" + n).qposadr[0]] for n in ("cafe_base_x", "cafe_base_y", "cafe_base_yaw")]
    return np.r_[np.asarray(context["origin"][:2]) + q[:2], q[2]]


HEAD_CAMERA = "zed2i_left"
# Finger encoder error vs. the closed target: ~0.004 rad closing on nothing, ~0.2 rad around a cola can.
FINGER_BLOCKED_RAD = .05  # calibration knob: re-measure for thinner items or a new hand
FINGER_SETTLED_RAD_S = .1  # fingers still closing after a slip are not "blocked" (calibration knob)


_head = {}  # sim, camera and renderer of the last scan, reused until the scene is rebuilt


def _head_renderer(sim):
    """Making a renderer takes ~2 s and blocks the sim loop (the Behavior Manager faults on >1 s of
    stale feedback); rendering with a kept one takes ~0.03 s. Rebuilt when the sim object changes."""
    from dataclasses import replace

    if _head.get("sim") is not sim:
        if "renderer" in _head:
            try:
                _head["renderer"].close()
            except Exception:  # the old sim may already be torn down
                pass
        camera = replace(sim._camera_for(HEAD_CAMERA), channels=("rgb", "depth", "seg"))
        _head.update(sim=sim, camera=camera, renderer=sim.make_renderer("gl", cameras=[camera], msaa=0))
    return _head["camera"], _head["renderer"]


def _head_camera_detections(sim, context):
    """Shelf items seen by the robot's own head RGB-D camera (no fixed scene cameras)."""
    from types import SimpleNamespace

    from shelf_perception import detect_frame

    camera, renderer = _head_renderer(sim)
    frame = renderer.render(sim.state)[HEAD_CAMERA]
    # Self-filter: drop the robot's own pixels so a hand beside an item is not merged into it
    # (a real robot does the same by projecting its URDF into the depth image).
    depth = np.asarray(frame["depth"]).squeeze().copy()
    robot = [i for i, name in sim.scene.handles.segmentation_names().items() if name == "__robot__"]
    depth[np.isin(np.asarray(frame["seg"]).squeeze(), robot)] = np.inf
    # Extrinsics: on the real robot, localization x head forward kinematics; the sim body pose stands in.
    body = sim.pipeline.solver.mj_data.body("deux_zed_left_camera_frame_optical")
    pose = np.eye(4)
    pose[:3, :3], pose[:3, 3] = body.xmat.reshape(3, 3), body.xpos
    posed = SimpleNamespace(world_matrix=pose, intrinsics=camera.intrinsics, near=camera.near, name=HEAD_CAMERA)
    return detect_frame(np.asarray(frame["rgb"])[..., :3], depth, posed, context["origin"][2] + context["height"])


def _fingers_blocked(sim, session, hand, settled=True):
    """Joint-encoder grasp check: fingers that stopped short of their target are closed on something.
    `settled=False` skips the speed gate for checks while the arm moves (lifting shakes the fingers)."""
    solver = sim.pipeline.solver
    model = solver.mj_model
    drives = np.asarray(session.arms[hand].gripper.coords)
    joints = model.actuator_trnid[drives, 0]
    measured = solver.mj_data.qpos[model.jnt_qposadr[joints]]
    speed = solver.mj_data.qvel[model.jnt_dofadr[joints]]
    target = sim.pipeline.control.joint_target_q.numpy()[drives]
    return bool(np.abs(measured - target).max() > FINGER_BLOCKED_RAD
                and (not settled or np.abs(speed).max() < FINGER_SETTLED_RAD_S))


def _settle_fingers(sim, session, hand, max_steps=60):
    """Step until the fingers stop moving (a real gripper reports 'motion done' the same way)."""
    solver = sim.pipeline.solver
    joints = solver.mj_model.actuator_trnid[np.asarray(session.arms[hand].gripper.coords), 0]
    for _ in range(max_steps):
        if np.abs(solver.mj_data.qvel[solver.mj_model.jnt_dofadr[joints]]).max() < FINGER_SETTLED_RAD_S:
            return
        yield


def get_hand_state(sim, session):
    """Per hand, from robot-side signals only: grasp memory + finger encoders (no sim contact truth).

    status: "holding" (item = remembered object, or "unknown"), "empty", or "dropped" (memory says
    holding but the fingers closed fully)."""
    state = {}
    for hand, panel in session.arms.items():
        remembered = getattr(panel.gripper, "item", None) if isinstance(panel.gripper, HeldGripper) else None
        blocked = _fingers_blocked(sim, session, hand)
        if blocked:
            state[hand] = dict(status="holding", item=remembered or "unknown")
        else:
            state[hand] = dict(status="dropped" if remembered else "empty", item=None)
    return state


def scan_object(sim, context, session=None):
    """Shelf items seen by the head camera, in world and base frames, plus each hand's state."""
    from shelf_perception import ShelfTracker

    # A fresh tracker per scan only names the detections (kind, kind_2, ... by position); no history.
    positions = ShelfTracker().update(_head_camera_detections(sim, context), [])
    bx, by, yaw = _base_pose(sim, context)
    c, s = np.cos(-yaw), np.sin(-yaw)
    objects = {}
    for track, xyz in positions.items():
        dx, dy = xyz[0] - bx, xyz[1] - by
        objects[track] = dict(kind=track.split("_")[0], world=np.round(xyz, 4).tolist(),
                              base=[round(c*dx - s*dy, 4), round(s*dx + c*dy, 4)])
    scene = dict(base=np.round([bx, by, np.rad2deg(yaw)], 3).tolist(), objects=objects)
    if session is not None:
        scene["hands"] = get_hand_state(sim, session)
    return scene


SELECT_RADIUS_M = .03  # calibration knob: how far an item may sit from its planned spot and still be that item


def _nearest(objects, object, spot):
    """Scan name of the `object` item nearest the world (x, y) `spot`, and its distance."""
    candidates = [t for t, o in objects.items() if o["kind"] == object]
    if not candidates:
        raise RuntimeError(f"No {object} visible to the head camera")
    distance = {t: float(np.linalg.norm(np.array(objects[t]["world"][:2]) - spot[:2])) for t in candidates}
    track = min(candidates, key=distance.get)
    return track, distance[track]


def _pick_target(sim, context, hand, object, track=None, near=None):
    """World XYZ of `track`, of the `object` item within SELECT_RADIUS_M of the world spot `near`,
    or of the `object` item nearest to the given hand's wrist."""
    objects = scan_object(sim, context)["objects"]
    if track is not None:
        if track not in objects:
            raise RuntimeError(f"{track} is not visible to the head camera")
        return track, np.array(objects[track]["world"])
    if near is not None:
        track, distance = _nearest(objects, object, np.asarray(near))
        if distance > SELECT_RADIUS_M:
            raise RuntimeError(f"The selected {object} is gone: nearest {track} is {distance:.3f} m from it")
        return track, np.array(objects[track]["world"])
    wrist = sim.pipeline.solver.mj_data.body(f"deux_{hand}_arm_hand").xpos
    track, _ = _nearest(objects, object, wrist)
    return track, np.array(objects[track]["world"])


@lru_cache(maxsize=None)
def _demo_offsets(origin_xy):
    """Per (hand, object): base-frame (forward, left) of the item at the start of each packaged demonstration."""
    from pick_tools import catalog

    offsets = {}
    for key, entries in catalog().items():
        rows = []
        for folder, pos, _, _ in entries:
            with np.load(folder) as steps:
                x, y, yaw = steps["joint_q"][0][:3]  # deux_cafe_base_x, _y, _yaw (relative to the scene origin)
            dx, dy = pos[:2] - np.asarray(origin_xy) - [x, y]
            c, s = np.cos(-yaw), np.sin(-yaw)
            rows.append([c*dx - s*dy, s*dx + c*dy])
        offsets[key] = np.array(rows)
    return offsets


def grasp_distribution(context, hand, object):
    """Where the demonstrations held the item, in the base frame: mean and the largest deviation per axis."""
    rows = _demo_offsets(tuple(float(v) for v in context["origin"][:2]))[hand, object]
    mean = rows.mean(axis=0)
    return dict(mean=np.round(mean, 4).tolist(), half_width=np.round(np.abs(rows - mean).max(axis=0), 4).tolist(),
                demos=len(rows))


def select_object(sim, session, context, object, x, y):
    """Find the `object` item at the planned world spot (x, y) in a fresh scan and make it the pick target.

    Scan names (cola, cola_2, ...) can swap between scans; the world spot does not, so a plan names an
    item by kind + where it saw it. `in_distribution` tells, per hand, whether the item already sits
    inside the demonstrations' base-frame spread, i.e. whether move_to put the robot where it was trained."""
    objects = scan_object(sim, context)["objects"]
    track, distance = _nearest(objects, object, np.array([x, y]))
    if distance > SELECT_RADIUS_M:
        raise RuntimeError(f"No {object} within {SELECT_RADIUS_M} m of ({x}, {y}): nearest {track} is {distance:.3f} m away")
    item = objects[track]
    session.selected_object = dict(object=object, world=item["world"])  # read back by pick
    base = np.array(item["base"])
    hands = {}
    for hand in HANDS:
        spread = grasp_distribution(context, hand, object)
        inside = np.abs(base - spread["mean"]) <= spread["half_width"]
        hands[hand] = dict(spread, in_distribution=bool(inside.all()))
    return dict(object=object, track=track, world=item["world"], base=item["base"],
                moved_m=round(distance, 4), hands=hands)


def _reaches(sim, hand, object, position):
    """IK-only check (no motion): can this arm hit touch and pinch poses from the current base?"""
    calibration = CALIBRATION[hand, object]
    model, live = sim.pipeline.solver.mj_model, sim.pipeline.solver.mj_data
    scratch = mujoco.MjData(model)
    scratch.qpos[:] = live.qpos  # current base and lift: a plan's move_to(dx, dy, dz) decides both
    arm_joints = np.array([model.joint(f"deux_arm_{hand[0]}_joint{i}").id for i in range(1, 8)])
    scratch.qpos[model.jnt_qposadr[arm_joints]] = calibration["preshape_arm"]  # same seed pick starts from
    mujoco.mj_kinematics(model, scratch)
    wrist = model.body(f"deux_{hand}_arm_hand").id
    try:
        for stage in ("touch", "pinch"):
            rotation = Rotation.from_quat(calibration[stage + "_quat"]).as_matrix()
            solve_wrist_ik(model, scratch, arm_joints, wrist, position + calibration[stage + "_xyz"], rotation)
    except ValueError as error:
        return False, str(error)
    return True, ""


def get_grasp_options(sim, session, context, object, track=None):
    """One row per hand: free?, reachable from here?, and the base pose that makes it reachable."""
    hands = get_hand_state(sim, session)
    base = _base_pose(sim, context)
    rows = []
    for hand in HANDS:
        target, position = _pick_target(sim, context, hand, object, track)
        dx, dy, yaw, _ = CALIBRATION[hand, object]["dock"]
        goal = np.r_[position[:2] + [dx, dy], yaw]
        holding = hands[hand]["status"] == "holding"
        row = dict(hand=hand, target=target, executor="primitive_ik", hand_status=hands[hand]["status"],
                   free=not holding, holding=[hands[hand]["item"]] if holding else [],
                   base_goal=np.round(goal, 3).tolist(), lift_goal=CALIBRATION[hand, object]["dock"][3],
                   base_move_m=round(float(np.linalg.norm(goal[:2] - base[:2])), 3))
        row["reachable_here"], row["why_not"] = _reaches(sim, hand, object, position) if row["free"] else (False, "hand busy")
        row["usable_now"] = row["free"] and row["reachable_here"]
        rows.append(row)
    return rows


def pick(sim, session, context, hand, object, track=None):
    """Primitive pickup from the current base and lift: preshape, touch, pinch, raise. The other hand may hold an item.
    Without `track` it takes the item select_object chose (if of this kind), else the one nearest the wrist."""
    calibration = CALIBRATION[hand, object]
    contacts = context["hand_contacts"]
    other = "left" if hand == "right" else "right"
    state = get_hand_state(sim, session)[hand]
    if state["status"] == "holding":
        raise RuntimeError(f"{hand} hand already holds {state['item']}")
    selected = getattr(session, "selected_object", None)
    near = selected["world"] if track is None and selected and selected["object"] == object else None
    target, position = _pick_target(sim, context, hand, object, track, near)
    with Motion(sim, session, hand) as motion:
        other_items = list(contacts(sim)[other])

        def check_contact():
            # Sim-only safety net (sim contact truth); a real robot detects collisions from joint torque/current.
            touching = contacts(sim)
            items = touching[hand]
            if list(touching[other]) != other_items or len(items) > 1 or any(context["kinds"].get(n) != object for n in items):
                raise RuntimeError(f"Unintended hand contact during pickup of {target}: {touching}")

        yield from motion.move(np.r_[motion.arm, motion.fingers],
                               np.r_[calibration["preshape_arm"], calibration["open_fingers"]], 1., check=check_contact)
        for stage, seconds in (("touch", 1.25), ("pinch", None)):
            pos = position + calibration[stage + "_xyz"]
            rot = Rotation.from_quat(calibration[stage + "_quat"]).as_matrix()
            if seconds:
                yield from motion.move_wrist(pos, rot, seconds, check=check_contact)
            else:
                arm = motion.solve_ik(pos, rot)
                yield from motion.move(np.r_[motion.arm, motion.fingers],
                                       np.r_[arm, calibration["closed_fingers"]], .65, check=check_contact)
        yield from _settle_fingers(sim, session, hand)
        if not _fingers_blocked(sim, session, hand):
            raise RuntimeError(f"Pinch closed on nothing for {target}")

        def check_grip():
            check_contact()
            if not _fingers_blocked(sim, session, hand, settled=False):
                raise RuntimeError(f"Lost {target} while lifting")

        yield from _lift_arm(motion, check_grip)
        # Postcondition by re-observation: the head camera no longer sees an `object` where the target stood.
        left_behind = [d for d in _head_camera_detections(sim, context)
                       if d.kind == object and np.linalg.norm(d.xyz[:2] - position[:2]) < .03]
        if left_behind:
            raise RuntimeError(f"{target} is still on the shelf after the lift")
        panel = session.arms[hand]
        panel.gripper = HeldGripper(panel, motion.values)
        panel.gripper.item = object  # grasp memory, read back by get_hand_state
        panel.grip_request = 1.
        if near is not None:
            session.selected_object = None  # the selected item left the shelf
        print(f"pick: {target} ({object}) held by {hand}", flush=True)
        return target


def place(sim, session, context, hand):
    """Lower and release the held item where the hand already is (it must be above the tray).
    Carrying it there stays the planner's job (navigate_to, or primitive_place.transport)."""
    from delivery import tray_items
    from primitive_place import release

    held = context["hand_contacts"](sim)[hand]
    if len(held) != 1:
        raise RuntimeError(f"{hand} hand holds {held}, expected exactly one item")
    with Motion(sim, session, hand) as motion:
        prior = tray_items(sim, context["kinds"], context["tray"], context["hand_contacts"])
        yield from release(motion, hand, held[0], context, prior)


TRAVEL_LIFT = -.005  # primitive_pick travels at dock lift + 0.10 m


def _fold_free_arms(motion, sim, session):
    """Fold the arms that hold nothing into the ready pose; arms holding an item keep their pose.

    This is the arm pose every GR00T training episode starts from (2sin0/deux-cola-both-hands-1000). The
    arms stay out of the head image and clear of front-row items 0.46 m ahead; with the shoulder at .55
    the fingers reached over the shelf and knocked those items down during the approach."""
    ready = np.array([.999, -.499, 0, 1.749, 0, 0, 0])
    hands = get_hand_state(sim, session)
    free = [(session.arms[s].ik.arm_dofs, ready if s == "left" else -ready)
            for s in HANDS if hands[s]["status"] != "holding"]
    if free:
        yield from motion.move(np.concatenate([d for d, _ in free]), np.concatenate([q for _, q in free]), 2.)


def fold_arms(sim, session, context):
    """Fold the free arms out of the head camera's view (arms holding an item stay put)."""
    with Motion(sim, session, "right") as motion:
        yield from _fold_free_arms(motion, sim, session)


LIFT = "deux_lift_joint"
LIFT_TOLERANCE_M = .012  # raising sags ~6 mm under load and settles slowly (calibration knob)


def _lift(sim):
    """Measured lift height (m)."""
    solver = sim.pipeline.solver
    return float(solver.mj_data.qpos[solver.mj_model.joint(LIFT).qposadr[0]])


def _lift_command(sim):
    """Last commanded lift height: dz adds to this, so the ~1 cm tracking error does not accumulate."""
    axis = sim.model.joint_qd_start.numpy()[sim.model.joint_label.index("deux/lift_joint")]
    return float(sim.pipeline.control.joint_target_q.numpy()[axis])


def move_to_pose(sim, session, context, goal, lift=None):
    """Harness helper (not a planner skill): drive to world (x, y, yaw), then set the lift if given.
    For a safe drive it raises the lift and folds the free arms first."""
    from cafe_navigation import drive_to

    with Motion(sim, session, "right") as motion:
        yield from motion.move(motion.axes[3:4], [max(motion.values[motion.axes[3]], TRAVEL_LIFT)], 1.2)
        yield from _fold_free_arms(motion, sim, session)
        yield from drive_to(motion, context["origin"], context["costmap"], np.asarray(goal, dtype=float))
        if lift is not None:
            yield from motion.move(motion.axes[3:4], [lift], 1.2, tolerance=LIFT_TOLERANCE_M)


def move_to(sim, session, context, dx=0., dy=0., dz=0.):
    """Move by dx (forward) and dy (left) metres in the robot's own frame, keeping its heading, and
    raise (+) or lower (-) the lift by dz metres. Lift range: -0.65 (bottom) .. 0 (top)."""
    lift = _lift_command(sim) + dz
    model = sim.pipeline.solver.mj_model
    low, high = model.jnt_range[model.joint(LIFT).id]
    if not low <= lift <= high:
        raise RuntimeError(f"Lift target {lift:.3f} m is outside {low:.2f}..{high:.2f} (now {_lift_command(sim):.3f}, dz {dz:+.3f})")
    if dx == 0 and dy == 0:
        with Motion(sim, session, "right") as motion:
            yield from motion.move(motion.axes[3:4], [lift], 1.2, tolerance=LIFT_TOLERANCE_M)
        return
    x, y, yaw = _base_pose(sim, context)
    goal = [x + np.cos(yaw)*dx - np.sin(yaw)*dy, y + np.sin(yaw)*dx + np.cos(yaw)*dy, yaw]
    yield from move_to_pose(sim, session, context, goal, lift)

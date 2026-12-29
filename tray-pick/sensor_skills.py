"""Observation-driven DEUX skills. Inputs are calibration, RGB-D estimates and encoder readings."""
from functools import partial
import os
from types import SimpleNamespace

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from assets import bakery_box
from collect_continuous import compile_guide, physics_state
from deux_robot import SOURCE_HAND_OPEN
import layout
from packing import hand_contacts, pack
from pickup import MOCHI_OPEN, MOCHI_PINCH
from tray_perception import surface_height


def ground(model, joints, poses):
    """Populate every dynamic coordinate from sensors, never a saved scene state."""
    data = mj.MjData(model)
    data.qpos[:] = np.nan
    ids = model.actuator_trnid[:, 0]
    if joints.shape != (model.nu,) or not np.isfinite(joints).all():
        raise ValueError("Invalid joint observation")
    # Measured soft-stop deflection can be a few microradians beyond the command limit.
    limited = model.jnt_limited[ids].astype(bool)
    data.ctrl[:] = joints
    data.ctrl[limited] = np.clip(joints[limited], *model.jnt_range[ids[limited]].T)
    if np.max(abs(data.ctrl-joints)) > .005:
        raise ValueError("Joint observation outside the calibrated limits")
    data.qpos[model.jnt_qposadr[ids]] = data.ctrl
    sources = {}
    for kind in ("mochi", "bread"):
        slots = [model.body(i) for i in range(model.nbody) if model.body(i).name.startswith(kind+"_")]
        observed = [p for p in poses if p["kind"] == kind]
        if len(observed) != len(slots):
            raise RuntimeError(f"Inventory mismatch for {kind}: {len(observed)} detected, {len(slots)} requested")
        for slot, pose in zip(slots, observed, strict=True):
            j = model.jnt_qposadr[slot.jntadr[0]]
            data.qpos[j:j+3] = pose["xyz"]
            data.qpos[j+3:j+7] = Rotation.from_euler("z", pose["yaw_deg"], degrees=True).as_quat(scalar_first=True)
            sources[slot.name] = pose["xyz"]
    if not sources or len(poses) != len(sources) or not np.isfinite(data.qpos).all():
        raise ValueError("Incomplete observation for the station model")
    mj.mj_fwdPosition(model, data)
    return data, sources


def tune_mochi_grasp(hand, hz):
    """Delay closure within the existing hold so the thumb clears the rim on descent."""
    delay = round(.12 * hz)
    opened = np.flatnonzero(np.max(abs(hand - MOCHI_OPEN), axis=1) < 1e-5)
    closed = np.max(abs(hand - MOCHI_PINCH), axis=1) < 1e-5
    pinched = np.flatnonzero(closed)
    if not len(opened) or not len(pinched) or opened[0] >= pinched[0]:
        raise RuntimeError("Missing mochi grasp transition")
    end = pinched[0]
    start = opened[opened < end][-1]
    if end + delay >= len(hand) or not closed[end:end+delay+1].all():
        raise RuntimeError("Mochi hold too short for delayed closure")
    # Shift the smoothed finger samples only. Preserve wrist motion and release timing.
    hand[start:end+delay] = hand[np.maximum(start, np.arange(start, end+delay) - delay)]


def plan(model, joints, poses, trace, *, depth_grid=None, packed_poses=None):
    """Compile the calibrated grasp, lift, transfer and release without dynamics or live contacts."""
    data, sources = ground(model, joints, poses)
    targets = list(sources)
    joint_names = [model.joint(i).name for i in model.actuator_trnid[:, 0]]
    arm = np.array([joint_names.index(f"deux_arm_r_joint{i}") for i in range(1, 8)])
    fingers = np.array([i for i, name in enumerate(joint_names) if name.startswith("deux_right_hand_")])
    values = data.ctrl.astype(np.float32)
    control = SimpleNamespace(numpy=lambda: values, assign=lambda q: np.copyto(values, q))
    solver = SimpleNamespace(mj_model=model, mj_data=data, update_data_interval=0)
    pipeline = SimpleNamespace(solver=solver, control_hz=50, control=SimpleNamespace(joint_target_q=control))
    lift = np.array([joint_names.index("deux_lift_joint")])
    robot = SimpleNamespace(joint_label=["deux/lift_joint"], joint_qd_start=SimpleNamespace(numpy=lambda: lift))
    sim = SimpleNamespace(model=robot, pipeline=pipeline, step_count=1, state=None, depth_grid=depth_grid)
    panel = SimpleNamespace(ik=SimpleNamespace(arm_dofs=arm, ee_pose=lambda _: (None, None)),
                            gripper=SimpleNamespace(coords=fingers, open_q=np.array(SOURCE_HAND_OPEN["right"])),
                            suspended=False, aim=lambda *_, **__: None)
    x, y, z = layout.X+layout.NEAR, layout.Y-.18, layout.Z+layout.FLOOR+.001
    guide = partial(pack, sensor_guided=True, packed_poses=packed_poses, references=dict(bread=(x, y, z), mochi=(x-.003, y, z)),
                    box_origin=layout.packing_box_origin(bakery_box.WIDTH),
                    contacts=partial(hand_contacts, kinds=targets))
    config = dict(hz=50, targets=targets, mode="plan_only")
    if packed_poses is not None:
        sweets = sum(n.startswith("mochi") for n in targets)
        if sweets >= 3:
            config["first_layout"] = "default"
        elif sweets >= 2 and len(targets)-sweets >= 2:
            config["first_layout"] = "left_strip"
    _, commands, placements = compile_guide(guide, sim, panel, None, config,
                                            preview_state=physics_state(model, data), trace=trace)
    if packed_poses is not None:
        if len(placements) != 1 or set(placements) & packed_poses.keys():
            raise RuntimeError("Expected one new package")
        name = next(iter(placements))
        if name.startswith("mochi_") and os.getenv("TRAY_PLANNER") == "curobo":
            hand = commands[:, fingers]
            tune_mochi_grasp(hand, config["hz"])
            commands[:, fingers] = hand
        address = model.jnt_qposadr[model.body(name).jntadr[0]]
        packed_poses[name] = data.qpos[address:address+7].copy()
    elif set(placements) != set(sources):
        raise RuntimeError("Incomplete packing plan")
    if not len(commands) or not np.isfinite(commands).all():
        raise RuntimeError("Incomplete packing plan")
    return commands, placements, sources


def check_release(depth, camera, source):
    height = surface_height(depth, camera, source)
    return dict(source_height_m=height, cleared=height is not None and abs(height) < .012)


def check_box(depth, camera, placements):
    heights = {n: surface_height(depth, camera, p, .04) for n, p in placements.items()}
    confirmed = bool(heights) and all(
        h is not None and (.08 < h < .22 if n.startswith("bread") else .018 < h < .065)
        for n, h in heights.items()
    )
    return heights, confirmed


def release_frames(thumb_commands, count):
    """Identify release windows from the final spline, even if the object limits finger closure."""
    frames = []
    closing = False
    for i, angle in enumerate(thumb_commands):
        if angle < -.93:
            closing = True
        elif closing and angle > -.65:
            frames.append(i)
            closing = False
    if closing or len(frames) != count:
        raise RuntimeError("Gripper sequence does not match the package count")
    return frames

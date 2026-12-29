"""Generate and validate a single front-row pickup at 30 Hz."""
import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from layout import X, Y, NEAR, Z, FLOOR
from pickup import ARM, PINCH, MOCHI_GRASP, MOCHI_OPEN, MOCHI_PINCH, MOCHI_HOLD, package_yaw

FPS = 30
HOLD_FRAMES = 2 * FPS
SETTLE_FRAMES = 12
LIFT_THRESHOLD = .045
MAX_SPEED = .010
MAX_DRIFT = .005
ALIGN_FRAMES = 24
PACK_GRIP_FRAMES = 6


def stable_hold(positions, speeds, held, start_z, frames=HOLD_FRAMES):
    if len(positions) < frames:
        return False
    window = positions[-frames:]
    return (np.all(held[-frames:])
            and np.all(window[:, 2] - start_z > LIFT_THRESHOLD)
            and np.all(speeds[-frames:] <= MAX_SPEED)
            and np.all(np.linalg.norm(window - window[0], axis=1) <= MAX_DRIFT))


def initial_state(model, home, positions, yaws=None):
    data = mj.MjData(model)
    data.qpos[:] = home
    coords = model.jnt_qposadr[model.actuator_trnid[:, 0]]
    data.ctrl[:] = data.qpos[coords]
    data.ctrl[0] = -.075
    for offset, sign in ((8, -1), (22, 1)):
        data.ctrl[offset:offset+7] = np.array([0, 0, 0, .3, .2, -.3, -.2])*sign
    data.qpos[coords] = data.ctrl
    for i, name in enumerate(f"{kind}_{n}" for kind in ("bread", "mochi") for n in range(1, 4)):
        address = model.jnt_qposadr[model.body(name).jntadr[0]]
        data.qpos[address:address+3] = positions.get(name, (i, 0., -2.))
        if yaws and name in yaws:
            rotation = Rotation.from_quat(data.qpos[address+3:address+7], scalar_first=True)
            data.qpos[address+3:address+7] = (
                Rotation.from_euler("z", yaws[name], degrees=True) * rotation
            ).as_quat(scalar_first=True)
    mj.mj_step(model, data, nstep=100)
    mj.mj_forward(model, data)
    return data


def trajectory(model, data, episode, adjustment, frontal=False, lateral=0.):
    left = episode["hand"] == "left"
    sign = -1 if left else 1
    mochi = episode["target_kind"] == "mochi"
    arm = np.arange(1, 8) if left else np.arange(15, 22)
    joints = model.actuator_trnid[:, 0]
    coords = model.jnt_qposadr[joints]
    limits = model.jnt_range[joints[arm]].T
    ik = mj.MjData(model)
    ik.qpos[:] = data.qpos
    wrist = model.body("deux_right_arm_hand").id
    reference = np.array([X+NEAR-(.003 if mochi else 0.), Y-.18, Z+FLOOR])
    target = data.body(episode["target"]).xpos.copy()
    yaw = package_yaw(data.body(episode["target"]))
    turn = Rotation.from_euler("z", sign*yaw)
    if left:
        target[1] = 2*Y-target[1]
    if np.shape(adjustment) != (3,):
        raise ValueError("Expected xyz correction only")
    jac = np.empty((6, model.nv))

    def solve(seed, lift, offset=(0., 0., 0.), pitch=0.):
        ik.qpos[coords[15:22]] = seed
        ik.qpos[coords[0]] = lift
        mj.mj_kinematics(model, ik)
        goal = target + offset + adjustment + turn.apply(ik.xpos[wrist]-reference)
        orientation = (Rotation.from_euler("y", pitch, degrees=True) * turn
                       * Rotation.from_matrix(ik.xmat[wrist].reshape(3, 3)))
        q = seed.copy()
        ik.qpos[coords[0]] = -.075
        for _ in range(40):
            ik.qpos[coords[15:22]] = q
            mj.mj_kinematics(model, ik)
            mj.mj_comPos(model, ik)
            error = np.r_[goal-ik.xpos[wrist], (orientation*Rotation.from_matrix(
                ik.xmat[wrist].reshape(3, 3)).inv()).as_rotvec()]
            if np.linalg.norm(error) < .0002:
                break
            mj.mj_jacBody(model, ik, jac[:3], jac[3:], wrist)
            j = jac[:, model.jnt_dofadr[joints[15:22]]]
            step = j.T @ np.linalg.solve(j@j.T+.0001*np.eye(6), error)
            q = sign*np.clip(sign*(q+np.clip(step, -.12, .12)), *limits)
        return q

    seed, reference_lift = (MOCHI_GRASP, -.102) if mochi else (ARM, -.154)
    open_hand, pinch, hold = (MOCHI_OPEN, MOCHI_PINCH, MOCHI_HOLD) if mochi else (np.zeros(7), PINCH, PINCH)
    # Lateral is in tray coordinates. The left-arm reference is mirrored.
    lateral *= sign
    grasp = solve(seed, reference_lift, (0., .18*lateral, 0.))
    rear = episode.get("row") == "back"
    box_pickup = episode.get("align_above", False)
    approach_height = .19 if rear else .14
    pitch = 8. if box_pickup else 0.
    staging = solve(seed, reference_lift, (-.20 if rear else -.14, lateral, approach_height), pitch)
    above = solve(seed, reference_lift, (0., lateral, approach_height))
    lifted = solve(seed, reference_lift, (-.035, .50*lateral, .14))
    if box_pickup:
        above_offset = (0., .18*lateral, approach_height)
        entry = solve(seed, reference_lift, above_offset, pitch)
        aligned = solve(seed, reference_lift, above_offset)
    else:
        entry = solve(seed, reference_lift, (-.08, lateral, .025)) if frontal and not rear else above
    command = data.ctrl.copy()
    group = np.r_[arm, arm+7]
    phases = [(30, staging, open_hand), (24, entry, open_hand), (36, grasp, open_hand),
              (24, grasp, pinch), (48, lifted, hold), (SETTLE_FRAMES + HOLD_FRAMES, lifted, hold)]
    if lateral:
        # Move the held package clear of its neighbor before the vertical lift.
        clear = solve(seed, reference_lift, (-.045, .35*lateral, .025))
        phases[4:5] = [(17, clear, hold), (31, lifted, hold)]
    if box_pickup:
        phases.insert(2, (ALIGN_FRAMES, aligned, open_hand))
        phases[-1] = (SETTLE_FRAMES + PACK_GRIP_FRAMES, lifted, hold)
    for duration, pose, hand in phases:
        start = command[group].copy()
        end = sign*np.r_[pose, hand]
        for t in np.linspace(0, 1, duration+1)[1:]:
            command[group] = start + (end-start)*t*t*(3-2*t)
            yield command.copy()


def box_pickup_collision_mask(model, target):
    box = np.array([model.geom(i).name.startswith("bakery_box_") for i in range(model.ngeom)])
    hand_or_bag = np.array([name.startswith("deux_") or name == target
                           for name in (model.body(b).name for b in model.geom_bodyid)])
    mask = box[:, None] & hand_or_bag[None, :]
    return mask | mask.T


def attempt(model, home, episode, adjustment, observe=None, lateral=0.):
    positions = episode["positions"]
    data = initial_state(model, home, positions, episode.get("yaw_deg"))
    target = episode["target"]
    side = episode["hand"]
    names = [model.body(b).name for b in model.geom_bodyid]
    others = set(positions)-{target}
    start = data.body(target).xpos[2]
    velocity = model.jnt_dofadr[model.body(target).jntadr[0]]
    blocked = np.array([name in others for name in names])
    moving = np.array([name in positions or name.startswith("deux_") for name in names])
    forbidden = blocked[:, None] & moving[None, :]
    forbidden = forbidden | forbidden.T
    other_bodies = [model.body(name).id for name in others]
    initial_z = data.xpos[other_bodies, 2].copy()
    box_contacts = box_pickup_collision_mask(model, target) if episode.get("align_above") else None
    # Screen opening, approach and jaw closure before sending any controls.
    probe = mj.MjData(model)
    coords = model.jnt_qposadr[model.actuator_trnid[:, 0]]
    alignment = ALIGN_FRAMES if episode.get("align_above") else 0
    for frontal in ((False,) if alignment else (False, True)):
        commands = list(trajectory(model, data, episode, adjustment, frontal, lateral))
        probe.qpos[:] = data.qpos
        for command in commands[:114+alignment:3]:
            probe.qpos[coords] = command
            mj.mj_forward(model, probe)
            pairs = probe.contact.geom
            active = probe.contact.dist <= 0
            if box_contacts is not None and np.any(box_contacts[pairs[:, 0], pairs[:, 1]] & active):
                return "blocked box approach"
            hits = np.flatnonzero(forbidden[pairs[:, 0], pairs[:, 1]] & active)
            if hits.size:
                obstacle = next(names[g] for g in pairs[hits[0]] if names[g] in others)
                break
        else:
            break
    else:
        return f"blocked approach:{obstacle}"
    side_joints = slice(1, 8) if side == "left" else slice(15, 22)
    seed = MOCHI_GRASP if episode["target_kind"] == "mochi" else ARM
    probe.qpos[:] = data.qpos
    probe.qpos[coords[side_joints]] = -seed if side == "left" else seed
    mj.mj_kinematics(model, probe)
    wrist = model.body(f"deux_{side}_arm_hand").id
    reference_orientation = (Rotation.from_euler("z", package_yaw(data.body(target)))
                             * Rotation.from_matrix(probe.xmat[wrist].reshape(3, 3)))
    max_angle = 0.
    rows = []
    for action in commands:
        if observe is not None and len(rows) % 4 == 0:
            observe(data.qpos, len(rows))
        if len(rows) >= 54+alignment:
            actual = Rotation.from_matrix(data.xmat[wrist].reshape(3, 3))
            max_angle = max(max_angle, np.rad2deg((reference_orientation.inv()*actual).magnitude()))
            if max_angle > 10.:
                return "wrist orientation outside 10 degrees"
        touching = False
        for contact in data.contact:
            if contact.dist > 0:
                continue
            a, b = (names[g] for g in contact.geom)
            for item, link in ((a,b), (b,a)):
                if item == target and link.startswith(f"deux_{side}_hand_"):
                    touching = True
        rows.append((data.qpos.copy(), data.qvel.copy(), action, data.body(target).xpos.copy(),
                     np.linalg.norm(data.qvel[velocity:velocity+3]), touching))
        data.ctrl[:] = action
        for _ in range(16):
            mj.mj_step(model, data)
            pairs = data.contact.geom
            active = data.contact.dist <= 0
            if box_contacts is not None and np.any(box_contacts[pairs[:, 0], pairs[:, 1]] & active):
                return "box contact before transfer"
            hits = np.flatnonzero(forbidden[pairs[:, 0], pairs[:, 1]] & active)
            if hits.size:
                obstacle = next(names[g] for g in pairs[hits[0]] if names[g] in others)
                return f"distractor contact:{obstacle}"
        if np.any(data.xpos[other_bodies, 2] - initial_z >= .045):
            return "distractor lifted"
        mj.mj_forward(model, data)
    qpos, qvel, actions, xyz, speed, held = map(np.array, zip(*rows))
    lift = xyz[:, 2]-start
    hold_frames = PACK_GRIP_FRAMES if alignment else HOLD_FRAMES
    if not stable_hold(xyz, speed, held, start, hold_frames):
        window = xyz[-hold_frames:]
        drift = np.linalg.norm(window - window[0], axis=1).max()
        return (f"hold check: max lift {lift.max()*100:.1f} cm, "
                f"contact {held[-hold_frames:].sum()}/{hold_frames} frames, "
                f"speed {speed[-hold_frames:].max()*1000:.1f} mm/s, drift {drift*1000:.1f} mm")
    return dict(qpos=qpos, qvel=qvel, action=actions, lift=lift, held=held, target_xyz=xyz, speed=speed, max_wrist_angle_deg=max_angle)

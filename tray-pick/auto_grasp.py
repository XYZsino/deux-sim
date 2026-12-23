"""Generate and validate a single front-row pickup at 30 Hz."""
import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from layout import X, Y, NEAR, Z, FLOOR
from pickup import ARM, PINCH, MOCHI_HOVER, MOCHI_GRASP, MOCHI_HIGH, MOCHI_OPEN, MOCHI_PINCH, MOCHI_HOLD

FPS = 30
HOLD_FRAMES = 2 * FPS
SETTLE_FRAMES = 12
LIFT_THRESHOLD = .045
MAX_SPEED = .010
MAX_DRIFT = .005


def stable_hold(positions, speeds, held, start_z):
    if len(positions) < HOLD_FRAMES:
        return False
    window = positions[-HOLD_FRAMES:]
    return (np.all(held[-HOLD_FRAMES:])
            and np.all(window[:, 2] - start_z > LIFT_THRESHOLD)
            and np.all(speeds[-HOLD_FRAMES:] <= MAX_SPEED)
            and np.all(np.linalg.norm(window - window[0], axis=1) <= MAX_DRIFT))


def initial_state(model, home, positions):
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
    mj.mj_step(model, data, nstep=100)
    mj.mj_forward(model, data)
    return data


def trajectory(model, data, episode, adjustment):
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
    if left:
        target[1] = 2*Y-target[1]
    turn = Rotation.from_euler("z", adjustment[3])
    jac = np.empty((6, model.nv))

    def solve(seed, lift):
        ik.qpos[coords[15:22]] = seed
        ik.qpos[coords[0]] = lift
        mj.mj_kinematics(model, ik)
        goal = target + adjustment[:3] + turn.apply(ik.xpos[wrist]-reference)
        orientation = turn * Rotation.from_matrix(ik.xmat[wrist].reshape(3, 3))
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

    if mochi:
        poses = [solve(q, -.102) for q in (MOCHI_HOVER, MOCHI_GRASP, MOCHI_HIGH)]
        fingers = [MOCHI_OPEN, MOCHI_OPEN, MOCHI_PINCH, MOCHI_HOLD]
    else:
        poses = [solve(ARM, lift) for lift in (-.015, -.154, -.015)]
        fingers = [np.zeros(7), np.zeros(7), PINCH, PINCH]
    command = data.ctrl.copy()
    group = np.r_[arm, arm+7]
    for duration, pose, hand in zip((54, 36, 24, 48, SETTLE_FRAMES + HOLD_FRAMES),
                                    [*poses[:2], poses[1], poses[2], poses[2]], fingers+[fingers[-1]]):
        start = command[group].copy()
        end = sign*np.r_[pose, hand]
        for t in np.linspace(0, 1, duration+1)[1:]:
            command[group] = start + (end-start)*t*t*(3-2*t)
            yield command.copy()


def attempt(model, home, episode, adjustment):
    positions = episode["positions"]
    data = initial_state(model, home, positions)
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
    rows = []
    for action in trajectory(model, data, episode, adjustment):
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
            if np.any(forbidden[pairs[:, 0], pairs[:, 1]] & (data.contact.dist <= 0)):
                return "distractor contact"
        if np.any(data.xpos[other_bodies, 2] - initial_z >= .045):
            return "distractor lifted"
        mj.mj_forward(model, data)
    qpos, qvel, actions, xyz, speed, held = map(np.array, zip(*rows))
    lift = xyz[:, 2]-start
    if not stable_hold(xyz, speed, held, start):
        return f"lift {lift.max():.3f} touch {held.sum()}"
    return dict(qpos=qpos, qvel=qvel, action=actions, lift=lift, held=held, target_xyz=xyz, speed=speed)

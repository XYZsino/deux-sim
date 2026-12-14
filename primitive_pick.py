"""Shelf pickup from calibrated object-relative wrist poses and finger postures."""
import mujoco
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from cafe_navigation import drive_to
from motion_primitives import Motion
from pick_tools import HeldGripper

# Static calibration from forward kinematics at the preshape, touch and closure
# waypoints of episodes 047/157 (pizza) and 396/390 (can). Distances are metres.
CALIBRATION = {
    ('left', 'gopizza'): {
        "dock": [-0.620667, -0.195048, 0.011811, -0.1],
        "preshape_arm": [-0.558593, -0.812893, 0.558747, 1.97884, 0.214657, 0.767945, 0.921574],
        "open_fingers": [0.0, 0.477994, -0.09287, -0.472803, -0.647158, 0.719296, 0.135105],
        "touch_xyz": [-0.039468, 0.061931, 0.182901],
        "touch_quat": [-0.397543, 0.329691, 0.625547, -0.584768],
        "pinch_xyz": [-0.039596, 0.061963, 0.180432],
        "pinch_quat": [-0.397542, 0.329692, 0.625543, -0.584773],
        "closed_fingers": [0.0, 0.79332, -0.086435, -0.540307, -0.821836, 0.917804, -0.028666],
    },
    ('right', 'cola'): {
        "dock": [-0.614817, 0.187817, 0.0, -0.105],
        "preshape_arm": [-0.357901, 0.409216, 0.148764, -1.913963, 0.51101, -0.047575, 0.017744],
        "open_fingers": [-3.8e-05, -0.007435, 0.000415, 0.308767, 0.20468, -0.308742, -0.198894],
        "touch_xyz": [-0.097169, -0.108091, 0.087014],
        "touch_quat": [-0.046086, 0.718323, 0.008434, -0.69413],
        "pinch_xyz": [-0.090607, -0.102621, 0.072678],
        "pinch_quat": [-0.046086, 0.718323, 0.008434, -0.69413],
        "closed_fingers": [-0.003891, -0.768028, 0.04288, 1.205621, 0.683431, -1.2031, -0.085709],
    },
    ('left', 'cola'): {
        "dock": [-0.619504, -0.174511, 0.0, -0.105],
        "preshape_arm": [0.331743, -0.378243, -0.114721, 1.924622, -0.471738, 0.023485, 0.004011],
        "open_fingers": [5.3e-05, 0.010465, -0.000584, -0.308767, -0.20468, 0.308742, 0.198894],
        "touch_xyz": [-0.097169, 0.109091, 0.087014],
        "touch_quat": [0.046086, 0.718323, -0.008434, -0.69413],
        "pinch_xyz": [-0.090607, 0.103621, 0.072678],
        "pinch_quat": [0.046086, 0.718323, -0.008434, -0.69413],
        "closed_fingers": [0.003956, 0.780867, -0.043597, -1.205621, -0.683431, 1.2031, 0.085709],
    },
    ('right', 'gopizza'): {
        "dock": [-0.617019, 0.17752, 0.005245, -0.1],
        "preshape_arm": [0.546384, 0.791354, -0.566281, -2.027013, -0.182819, -0.767945, -1.015517],
        "open_fingers": [0.0, -0.477994, 0.09287, 0.472803, 0.647158, -0.719296, -0.135105],
        "touch_xyz": [-0.039477, -0.061933, 0.182907],
        "touch_quat": [-0.397543, -0.329691, 0.625547, 0.584768],
        "pinch_xyz": [-0.039621, -0.061965, 0.180457],
        "pinch_quat": [-0.397542, -0.329692, 0.625543, 0.584773],
        "closed_fingers": [0.0, -0.79332, 0.086435, 0.540307, 0.821836, -0.917804, 0.028666],
    },
}


def _lift_arm(motion, check):
    """Raise the elbow and hand using only the four proximal arm drives."""
    model = motion.model
    data = mujoco.MjData(model)
    data.qpos[:] = motion.data.qpos
    proximal = motion.arm[:4]
    joints = motion.arm_joints[:4]
    coords = model.jnt_qposadr[joints]
    limits = model.jnt_range[joints]
    wrist = motion.wrist_id
    start, rotation = motion.wrist_pose()
    rotation = Rotation.from_matrix(rotation)
    elbow = motion.arm_joints[3]
    elbow_z = motion.data.xanchor[elbow, 2]
    initial = motion.measured(proximal)

    def error(q):
        data.qpos[coords] = q
        mujoco.mj_kinematics(model, data)
        xyz = data.xpos[wrist] - (start + [0., 0., .108])
        tilt = (rotation.inv() * Rotation.from_matrix(data.xmat[wrist].reshape(3, 3))).as_rotvec()
        return np.r_[xyz * [.6, .6, 1.], .07 * tilt, .85 * (data.xanchor[elbow, 2] - elbow_z - .045)]

    solution = least_squares(error, initial, bounds=(limits[:, 0], limits[:, 1]))
    if not solution.success or abs(error(solution.x)[2]) > .015:
        raise RuntimeError("Unable to lift the hand with the wrist joints fixed")

    wrist_joints = motion.arm[4:]
    wrist_start = motion.measured(wrist_joints)
    excursion = 0.
    def monitor():
        nonlocal excursion
        check()
        excursion = max(excursion, float(np.max(abs(motion.measured(wrist_joints) - wrist_start))))
        if excursion > np.deg2rad(4.):
            raise RuntimeError(f"Wrist moved {np.rad2deg(excursion):.1f} degrees during arm lift")
    yield from motion.move(proximal, solution.x, 1.35, check=monitor)
    for _ in range(round(.5 * motion.hz)):
        yield
        monitor()
    rise = motion.wrist_pose()[0][2] - start[2]
    if rise < .08:
        raise RuntimeError(f"Proximal-arm lift raised the hand only {rise:.3f} m")
    print(f"Arm lift: hand {rise:.3f} m, elbow {motion.data.xanchor[elbow, 2]-elbow_z:.3f} m, "
          f"peak wrist-joint change {np.rad2deg(excursion):.2f} deg", flush=True)


def pickup_actions(sim, session, side, target, context, *, kind, position):
    """Pick from an estimated world-frame XYZ at the item’s shelf-contact reference."""
    calibration = CALIBRATION[side, kind]
    contacts = context["hand_contacts"]
    other = "left" if side == "right" else "right"
    if any(contacts(sim).values()):
        raise RuntimeError("Pickup requires clear hands")
    position = np.asarray(position, dtype=float)
    if position.shape != (3,) or not np.isfinite(position).all():
        raise ValueError("Expected a finite world-frame pickup position")
    shelf_x, _, shelf_z = position - context["origin"]
    shelf_y = position[1] - context.get("shelf_center_y", context["origin"][1])
    if not (.44 < shelf_x < .81 and abs(shelf_y) < 1 and abs(shelf_z - context["height"]) < .02):
        raise RuntimeError(f"{target} is outside the pickup shelf")
    dx, dy, yaw, lift = calibration["dock"]
    dock = np.r_[position[:2] + [dx, dy], yaw]

    def check_contact():
        touching = contacts(sim)
        items = touching[side]
        if touching[other] or len(items) > 1 or any(context["kinds"].get(n) != kind for n in items):
            raise RuntimeError(f"Unintended hand contact during pickup of {target}: {touching}")

    def wrist_goal(stage):
        pos = position + calibration[stage + "_xyz"]
        rot = Rotation.from_quat(calibration[stage + "_quat"])
        return pos, rot.as_matrix()

    def navigate(motion):
        axes = motion.axes
        # Clear the delivered cargo vertically before folding both arms for travel.
        clearance = max(motion.values[axes[3]], lift + .10)
        yield from motion.move(axes[3:4], [clearance], 1.2, check=check_contact)
        ready = np.array([.55, -.5, 0, 1.94, 0, 0, 0])
        left = session.arms["left"].ik.arm_dofs
        right = session.arms["right"].ik.arm_dofs
        fingers = session.arms[side].gripper.open_q
        yield from motion.move(np.r_[left, right, motion.fingers], np.r_[ready, -ready, fingers], 2.,
                               check=check_contact)
        yield from drive_to(motion, context["origin"], context["costmap"], dock, check=check_contact)

    def align(motion):
        axes = motion.axes
        yield from motion.move(axes[3:4], [lift], 1., check=check_contact)
        yield from motion.move(np.r_[motion.arm, motion.fingers],
                               np.r_[calibration["preshape_arm"], calibration["open_fingers"]], 1., check=check_contact)

        touch, touch_rotation = wrist_goal("touch")
        yield from motion.move_wrist(touch, touch_rotation, 1.25, check=check_contact)

    def pick(motion):
        pinch, pinch_rotation = wrist_goal("pinch")
        arm = motion.solve_ik(pinch, pinch_rotation)
        yield from motion.move(np.r_[motion.arm, motion.fingers],
                               np.r_[arm, calibration["closed_fingers"]], .65, check=check_contact)
        touching = contacts(sim)[side]
        if len(touching) != 1:
            raise RuntimeError(f"Pinch did not contact a {kind} for track {target}")
        held_name = touching[0]
        body = sim.pipeline.solver.mj_data.body(held_name)
        initial_height = float(body.xpos[2])

        def check_grip():
            check_contact()
            if contacts(sim)[side] != [held_name]:
                raise RuntimeError(f"Lost {held_name} while lifting visual track {target}")

        yield from _lift_arm(motion, check_grip)
        if body.xpos[2] - initial_height < .045:
            raise RuntimeError(f"Object lift for track {target} was only {body.xpos[2]-initial_height:.3f} m")
        panel = session.arms[side]
        panel.gripper = HeldGripper(panel, motion.values)
        panel.grip_request = 1.
        print(f"Primitive pickup {target}: {held_name} held by {side}, lift {body.xpos[2]-initial_height:.3f} m", flush=True)
        return held_name

    return navigate, align, pick


def pickup(sim, session, side, target, context, *, kind, position):
    actions = pickup_actions(sim, session, side, target, context, kind=kind, position=position)
    with Motion(sim, session, side) as motion:
        for action in actions:
            result = yield from action(motion)
    return result

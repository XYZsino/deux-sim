"""Transport a held café item and release it onto measured tray support."""
import numpy as np

from cafe_navigation import drive_to
from delivery import tray_items
from motion_primitives import Motion


def landing_xy(tray, kinds, supported, side, target, counts):
    """Return a world XY target for the object's body origin."""
    center = np.asarray(tray[:2])
    heading = np.deg2rad(tray[2])
    long_axis = np.array([np.cos(heading), np.sin(heading)])
    short_axis = np.array([-long_axis[1], long_axis[0]])
    if counts.get("mochi") == 2:
        return center + (-.072 if supported else .072) * long_axis
    cans = counts.get("cola", 0)
    if sum(counts.values()) == 1:
        return center
    if kinds[target] == "gopizza":
        pizzas = counts.get("gopizza", 0)
        if pizzas <= 2:
            x, y = (-.062 if pizzas == 1 else -.052), 0.
        else:
            x, y = -.067, -.055
    elif cans == 1:
        x, y = (.095, .054) if side == "left" else (.085, -.052)
    else:
        if cans == 2:
            slots = [(.085, -.052), (.068, .055)]
        elif counts.get("gopizza", 0):
            slots = [(.141, -.047), (.095, .054), (.068, -.047), (.026, .047)]
        else:
            third = (-.090, -.015) if cans == 3 else (-.052, -.055)
            slots = [(.068, -.055), (.068, .055), third, (-.052, .055)]
        x, y = slots[sum(kinds[n] == "cola" for n in supported)]
    return center + x * long_axis + y * short_axis


def transport(motion, side, target, context, prior):
    sim = motion.sim
    tray, kinds = context["tray"], context["kinds"]
    origin = np.asarray(context["origin"][:2])
    table_dock = context["table_dock"]
    costmap = context["costmap"]
    contacts = context["hand_contacts"]
    body = motion.data.body(target)
    axes = motion.axes
    hz = motion.hz

    def require_hold():
        if contacts(sim)[side] != [target]:
            raise RuntimeError(f"{target}: lost {side} hand contact during transfer")

    carrying_box = kinds[target] == "gopizza"
    travel_time_per_meter = 2.5 if carrying_box else 5.0

    require_hold()
    goal = landing_xy(tray, kinds, prior, side, target, context["counts"])
    base_xy = origin + motion.measured(axes[:2])
    radial = body.xpos[:2] - base_xy
    approach = np.asarray(tray[:2]) - table_dock
    heading = np.arctan2(approach[1], approach[0])
    grasp_angle = np.arctan2(radial[1], radial[0]) - motion.measured(axes[2:3])[0]
    # Search around the tray while preserving the measured base-to-object reach.
    angles = [heading]
    for degrees in range(5, 181, 5):
        angles.extend([heading + np.deg2rad(degrees), heading - np.deg2rad(degrees)])
    def docking_pose():
        for extra_reach in np.arange(0., .201, .025):
            for angle in angles:
                direction = np.array([np.cos(angle), np.sin(angle)])
                xy = goal - (np.linalg.norm(radial) + extra_reach) * direction
                yaw = angle - grasp_angle
                if all(costmap.pose_clear(np.r_[xy + delta, yaw])
                       for delta in ((.012, .012), (-.012, .012), (.012, -.012), (-.012, -.012))):
                    return xy, yaw, extra_reach
        raise RuntimeError(f"{target}: no clear base docking pose around the landing point")

    base_goal, dock_yaw, extra_reach = docking_pose()
    if carrying_box:
        # Seat the thin box between the loaded fingers while keeping the wrist fixed.
        fingers = motion.fingers
        limits = motion.model.jnt_range[motion.joint_ids[fingers]]
        adjustment = np.array([0., -.213880, .246468, .146848, -.391581, -.113281, -.001297])
        if side == "right":
            adjustment *= -1
        targets = np.clip(motion.values[fingers] + adjustment, limits[:, 0], limits[:, 1])
        yield from motion.move(fingers, targets, .5, check=require_hold)

    def navigate(xy):
        yield from drive_to(motion, origin, costmap, np.r_[xy, dock_yaw], check=require_hold,
                            seconds_per_meter=travel_time_per_meter, turn_seconds=2.8 if carrying_box else 5.)

    if carrying_box and len(kinds) > len(prior) + 1:
        # Clear adjacent stock with the box level before the chassis pivots.
        departure = motion.measured(axes[:3])
        departure[:2] += origin - .14 * np.array([np.cos(departure[2]), np.sin(departure[2])])
        yield from drive_to(motion, origin, costmap, departure, seconds_per_meter=3., check=require_hold)
    yield from navigate(base_goal)
    # Base feedback compensates for the actual grasp offset under load.
    for _ in range(5):
        offset = goal - body.xpos[:2]
        if np.linalg.norm(offset) < .008:
            break
        correction = origin + motion.measured(axes[:2]) + offset
        if extra_reach or not costmap.pose_clear(np.r_[correction, dock_yaw]):
            wrist, rotation = motion.wrist_pose()
            yield from motion.move_wrist(wrist + np.r_[offset, 0.], rotation, .7, check=require_hold)
        else:
            yield from navigate(correction)
        for _ in range(round(.35 * hz)):
            yield
            require_hold()
    if np.linalg.norm(goal - body.xpos[:2]) > .015:
        raise RuntimeError(f"{target}: could not center the object above its landing point")


def release(motion, side, target, context, prior, *, release_q=None):
    sim = motion.sim
    tray, kinds = context["tray"], context["kinds"]
    kind = kinds[target]
    contacts = context["hand_contacts"]
    axes, hz = motion.axes, motion.hz
    model, data = motion.model, motion.data
    body = data.body(target)
    panel = motion.panel
    def supported():
        return target in tray_items(sim, kinds, tray, None)

    floor = next(i for i in range(model.ngeom) if model.geom(i).name.startswith("tray_floor_"))
    floor_z = data.geom_xpos[floor, 2] + model.geom_size[floor, 2]
    stack_height = .024 * sum(kinds[n] == "gopizza" for n in prior) if kind == "gopizza" else 0.
    clearance = body.xpos[2] - floor_z - stack_height
    lift = motion.values[axes[3]]
    wrist, rotation = motion.wrist_pose()
    initial_lift = motion.measured(axes[3:4])[0]
    arm_drop = min(.056 if kind == "gopizza" else .080, max(.020, clearance))
    # At a distant slot the arm may have less vertical travel; the lift covers the balance.
    for fraction in (1., .75, .5, .25):
        travel = fraction * arm_drop
        try:
            arm_goal = motion.solve_ik(wrist - [0., 0., travel], rotation)
        except ValueError:
            if fraction == .25:
                raise
        else:
            arm_drop = travel
            break
    lift_drop = max(0., clearance - arm_drop + .025)
    lift_goal = max(model.joint("deux_lift_joint").range[0], lift - lift_drop)
    descent = motion.move(np.r_[axes[3], motion.arm], np.r_[lift_goal, arm_goal], 1.66 if kind == "gopizza" else 2.)

    def check_hold():
        if target not in contacts(sim)[side]:
            raise RuntimeError(f"{target}: lost hand contact before supported release at "
                               f"{body.xpos[2] - floor_z:.3f} m above tray floor")

    check_hold()
    try:
        for _ in descent:
            yield
            check_hold()
            if supported():
                break
    finally:
        descent.close()
    for _ in range(round(hz)):
        if supported():
            break
        yield
        check_hold()
    if not supported():
        raise RuntimeError(f"{target}: arm descent ended before tray support")
    check_hold()
    arm_travel = wrist[2] - motion.wrist_pose()[0][2] - (initial_lift - motion.measured(axes[3:4])[0])
    print(f"Lowered {target} with arm by {arm_travel:.3f} m; support verified before opening", flush=True)

    yield from motion.move(motion.fingers, panel.gripper.open_q if release_q is None else release_q, .65)
    panel.grip_request = 0.
    for _ in range(round(1.5 * hz)):
        yield
        if supported() and target not in contacts(sim)[side]:
            break
    # Backing away at tray height drags the open fingertips across the pizza box.
    lift_first = kind in ("cola", "gopizza") or release_q is not None
    if lift_first:
        rise = .12 if kind == "gopizza" else .18
        yield from motion.move(axes[3:4], [motion.values[axes[3]] + rise], 2.)
    if release_q is not None:
        yield from motion.move(motion.fingers, panel.gripper.open_q, .5)
    yaw = motion.values[axes[2]]
    retreat = motion.values[axes[:2]] - .13 * np.array([np.cos(yaw), np.sin(yaw)])
    origin = np.asarray(context["origin"][:2])
    yaw_measured = motion.measured(axes[2:3])[0]
    yield from drive_to(motion, origin, context["costmap"], np.r_[origin + retreat, yaw_measured],
                        seconds_per_meter=1.4 / .13)
    if not lift_first:
        yield from motion.move(axes[3:4], [motion.values[axes[3]] + .12], 2.)

    stable = 0
    previous = body.xpos.copy()
    for _ in range(round(6 * hz)):
        yield
        resting = (prior | {target}) <= tray_items(sim, kinds, tray, contacts)
        stable = stable + 1 if resting and np.linalg.norm(body.xpos-previous) < .0005 else 0
        if stable >= round(.5 * hz):
            print(f"Released {target}; tray support and hand clearance verified", flush=True)
            return
        previous = body.xpos.copy()
    raise RuntimeError(f"{target}: tray support or hand clearance failed after release")


def deposit(sim, session, side, target, context):
    """Move the held instance to the tray and preserve previously placed cargo."""
    with Motion(sim, session, side) as motion:
        prior = tray_items(sim, context["kinds"], context["tray"], context["hand_contacts"])
        yield from transport(motion, side, target, context, prior)
        yield from release(motion, side, target, context, prior)

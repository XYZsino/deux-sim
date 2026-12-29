"""Fixed-base, right-hand pick and place for variable tray loads."""
from contextlib import nullcontext
from copy import copy
from types import SimpleNamespace
from itertools import combinations
import os

import mujoco
import numpy as np
from scipy.interpolate import CubicSpline, PchipInterpolator
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation, Slerp
from shapely.affinity import translate
from shapely.geometry import MultiPoint

from assets import bakery_box
from motion_primitives import Motion
from packing_skills import customer_layout, grasp_bread, grasp_mochi, plan_box_layout
from pickup import ARM, PINCH, MOCHI_GRASP, MOCHI_HIGH, MOCHI_HOLD, MOCHI_HOVER, MOCHI_OPEN, MOCHI_PINCH, MOCHI_REACH_CONTROL, package_yaw


MIN_SETTLED_GAP = .004
PLACEMENT_GAP = .016
# Support the fold with the thumb tip while easing the opposing proximal joints.
BAG_PINCH = PINCH + np.array([0., 0., .12, -.12, 0., .12, 0.])


class TrajectoryUnavailable(RuntimeError):
    """A candidate was rejected before commanding the robot."""


def bag_entry_clear(front_gap, right_gap):
    """Reserve swing clearance at the two walls approached by the hanging bag."""
    return front_gap >= .035 and right_gap >= .045


def collision_points(model, data, body_id):
    points = []
    for geom in np.flatnonzero(model.geom_bodyid == body_id):
        mesh = model.geom_dataid[geom]
        if mesh < 0 or not (model.geom_contype[geom] or model.geom_conaffinity[geom]):
            continue
        start = model.mesh_vertadr[mesh]
        vertices = model.mesh_vert[start:start + model.mesh_vertnum[mesh]]
        rotation = data.geom_xmat[geom].reshape(3, 3)
        points.append(vertices @ rotation.T + data.geom_xpos[geom])
    return np.concatenate(points)


def footprint(points):
    return MultiPoint(points[:, :2]).convex_hull


def settled_gaps(model, data, targets):
    shapes = [(name, footprint(collision_points(model, data, model.body(name).id))) for name in targets]
    return [(a, b, first.distance(second)) for (a, first), (b, second) in combinations(shapes, 2)]


class PackingMotion(Motion):
    def __init__(self, sim, session):
        super().__init__(sim, session, "right")
        self.overlap = getattr(session, "overlap", None)
        self.configure_ik()
        self.plan_only = getattr(session, "plan_only", False)
        if self.plan_only:
            session.advance = self.advance_kinematics

    def configure_ik(self):
        joints = self.joint_ids[self.arm]
        self.coords = self.model.jnt_qposadr[joints]
        self.bounds = self.model.jnt_range[joints].T
        self.lift_coord = self.model.jnt_qposadr[self.joint_ids[self.axes[0]]]
        self.scratch = mujoco.MjData(self.model)
        self.planner_backend = os.getenv("TRAY_PLANNER", "legacy")
        if self.planner_backend not in ("legacy", "curobo"):
            raise ValueError("TRAY_PLANNER must be 'curobo' or 'legacy'")
        self.sensor_guided = False
        self.interaction_target = None
        self.payload = None

    def optimized_move(self, reference, *, follow=False, contact=False, finger_motion=None, minimum=0.,
                       check=None, stop=None):
        from curobo_motion import optimize, tray_contacts

        blocked = tray_contacts(self.model, self.interaction_target, self.payload)
        body = self.data.body(self.payload) if self.payload else None
        def validate(positions):
            finger_samples = None
            if finger_motion is not None:
                finger_samples = []
                saved = self.values[self.fingers].copy()
                for u in np.linspace(0., 1., len(positions))[1:]:
                    finger_motion(u)
                    finger_samples.append(self.values[self.fingers].copy())
                self.values[self.fingers] = saved
            return self.swept_clear(positions[1:], body, blocked, finger_samples=finger_samples)

        failures = []
        # Keep the contact path first, then try Cartesian optimization for wrist waypoints.
        modes = ("optimize", "retime")
        if contact:
            modes = ("retime", "optimize") if follow else ("retime",)
        elif self.sensor_guided and self.payload is None:
            # Allow a new IK branch on free approaches. Preserve the calibrated release path first.
            modes = (*modes, "graph") if follow else ("graph", *modes)
        for mode in modes:
            try:
                positions, dt = optimize(self, reference, follow=follow, retime=mode == "retime",
                                         graph=mode == "graph")
            except RuntimeError as exc:
                failures.append(str(exc))
                continue
            if validate(positions):
                if mode == "graph":
                    print("[packing] Accepted cuRobo IK + RRT + TrajOpt path", flush=True)
                break
            failures.append(f"MuJoCo swept collision: {blocked(self.scratch)}")
        else:
            raise TrajectoryUnavailable("; ".join(failures))
        duration = max((len(positions)-1)*dt, minimum)
        steps = max(1, int(np.ceil(duration*self.hz)))
        for progress in np.linspace(0., 1., steps+1)[1:]:
            sample = progress*(len(positions)-1)
            i = min(int(sample), len(positions)-2)
            self.values[self.arm] = positions[i] + (sample-i)*(positions[i+1]-positions[i])
            if finger_motion is not None:
                finger_motion(progress)
            self.ctrl.assign(self.values)
            yield
            if stop and stop():
                return
            if collision := blocked(self.data):
                raise RuntimeError(f"Contact with a tray obstacle during cuRobo execution: {collision}")
            if check:
                check()

    def move(self, indices, goals, seconds, **options):
        indices = np.atleast_1d(indices)
        if self.planner_backend != "curobo" or not np.isin(self.arm, indices).all():
            yield from super().move(indices, goals, seconds, **options)
            return
        # Retain the calibrated timing windows for fingers while optimizing the arm.
        trial = copy(self)
        trial.values = self.values.copy()
        trial.values[self.arm] = self.measured(self.arm)
        trial.ctrl = SimpleNamespace(assign=lambda _: None)
        start = trial.values[indices].copy()
        profile = {k: v for k, v in options.items() if k in ("bend", "windows")}
        rows = np.array([start] + [trial.values[indices].copy()
                                 for _ in Motion.move(trial, indices, goals, seconds, **profile)])
        span = np.linspace(0., 1., len(rows))
        reference = PchipInterpolator(span, rows[:, np.isin(indices, self.arm)])
        fingers = indices[~np.isin(indices, self.arm)]
        finger_path = PchipInterpolator(span, rows[:, ~np.isin(indices, self.arm)]) if len(fingers) else None

        def finger_motion(progress):
            if finger_path is not None:
                self.values[fingers] = finger_path(progress)

        # Time-optimize the validated overhead arc without straightening it through the bag.
        overhead = "bend" in profile and self.interaction_target is None
        contact = "windows" in profile or self.payload is not None or overhead
        yield from self.optimized_move(reference, contact=contact, finger_motion=finger_motion,
                                       minimum=seconds if contact else 0., check=options.get("check"))

    def pose(self, arm=None, reference_lift=None):
        data = self.data
        if arm is not None:
            data = self.scratch
            data.qpos[:] = self.data.qpos
            data.qpos[self.coords] = arm
            if reference_lift is not None:
                data.qpos[self.lift_coord] = reference_lift
            mujoco.mj_kinematics(self.model, data)
        return data.xpos[self.wrist_id].copy(), Rotation.from_matrix(data.xmat[self.wrist_id].reshape(3, 3))

    def solve(self, position, orientation, seed, *, position_tolerance=.008):
        seed = np.clip(seed, *self.bounds)

        def error(arm):
            point, rotation = self.pose(arm)
            return np.r_[point-position, .22*(orientation * rotation.inv()).as_rotvec(), .003*(arm-seed)]

        result = least_squares(error, seed, bounds=self.bounds, max_nfev=100)
        residual = error(result.x)
        position_error = np.linalg.norm(residual[:3])
        angle_error = np.linalg.norm(residual[3:6]) / .22
        if position_error > position_tolerance or angle_error > .018/.22:
            raise RuntimeError(
                f"No wrist IK solution at the held torso height for {position.round(3)} "
                f"(position error {position_error*1000:.1f} mm, angle error {np.rad2deg(angle_error):.1f}°)"
            )
        return result.x

    def translated(self, arm, reference_lift, offset):
        position, orientation = self.pose(arm, reference_lift)
        return self.solve(position+offset, orientation, arm)

    def wrist_path(self, point, orientation, position_tolerance=.008, *, lift_arc=False):
        start, start_orientation = self.pose()
        turn = Slerp([0., 1.], Rotation.concatenate((start_orientation, orientation)))
        count = max(2, int(np.ceil(np.linalg.norm(point-start)/.035)))
        if lift_arc:
            # Start upward, then arrive over the box with an almost horizontal tangent.
            up = start + [0., 0., max(.045, .95*(point[2]-start[2]))]
            across = point - .50*(point-start)*[1., 1., 0.]
            count = max(6, count+2)
        fractions = np.linspace(0., 1., count+1)
        goals = [self.measured(self.arm)]
        for fraction in fractions[1:]:
            u = fraction
            waypoint = start+(point-start)*u
            if lift_arc:
                waypoint = (1-u)**3*start + 3*(1-u)**2*u*up + 3*(1-u)*u**2*across + u**3*point
            goals.append(self.solve(waypoint, turn(u*u*(3-2*u) if lift_arc else u), goals[-1],
                                    position_tolerance=max(.012, position_tolerance) if fraction < 1. else position_tolerance))
        return PchipInterpolator(fractions, goals)

    def wrist_move(self, point, orientation, seconds, check=None, path=None, stop=None):
        if path is None:
            path = self.wrist_path(point, orientation)
        if self.planner_backend == "curobo":
            contact = self.payload is not None or stop is not None
            yield from self.optimized_move(path, follow=True, contact=contact,
                                           minimum=seconds if contact else 0., check=check, stop=stop)
            return
        duration = max(seconds, np.linalg.norm(point-self.pose()[0])/.18)
        for t in np.linspace(0., 1., max(2, round(duration*self.hz)+1))[1:]:
            self.values[self.arm] = path(t**3 * (10 + t*(-15 + 6*t)))
            self.ctrl.assign(self.values)
            yield
            if stop and stop():
                return
            if check:
                check()

    def transfer_spline(self, path):
        # Retain the checked Cartesian IK knots and remove acceleration jumps at their joins.
        smooth = CubicSpline(path.x, path(path.x))
        progress = np.linspace(0., 1., 65)
        positions = smooth(progress)
        old_positions = path(progress)
        physical = self.model.jnt_range[self.joint_ids[self.arm]].T
        # Allow small spline excursions into the IK reserve while leaving tracking headroom.
        lower, upper = self.bounds + .25*(physical-self.bounds)
        lower = np.minimum(lower, old_positions)
        upper = np.maximum(upper, old_positions)
        if (np.any(positions < lower-1e-6) or np.any(positions > upper+1e-6)
                or np.max(np.abs(positions-old_positions)) > .025):
            return path
        return smooth

    def transfer_object(self, point, orientation, path, mochi, check, *, fingers=None, lift_arc=False, adaptive=False):
        minimum = 2.4 if lift_arc and not mochi else 0.
        if adaptive:
            if self.planner_backend == "curobo":
                path = self.transfer_spline(path)
            length = np.linalg.norm(np.diff(path(np.linspace(0., 1., 33)), axis=0), axis=1).sum()
            minimum = max(1.2 if mochi else 2., length/1.5)
        if self.planner_backend == "curobo":
            initial = self.values[self.fingers].copy()

            def finger_motion(progress):
                if fingers is not None:
                    self.values[self.fingers] = initial + progress*(fingers-initial)

            yield from self.optimized_move(path, follow=True, finger_motion=finger_motion,
                                           minimum=minimum, check=check)
            return
        smooth = self.transfer_spline(path)
        t = np.linspace(0., 1., 65)
        progress = t**3 * (10 + t*(-15 + 6*t))
        dprogress = 30*t**2*(1-t)**2
        ddprogress = 60*t*(1-t)*(1-2*t)
        # Scale the complete curve once using peak rates so rotation and translation finish together.
        velocity = smooth(progress, 1) * dprogress[:, None]
        acceleration = (smooth(progress, 2) * dprogress[:, None]**2
                        + smooth(progress, 1) * ddprogress[:, None])
        start, rotation = self.pose()
        distance = np.linalg.norm(point-start)
        angle = (orientation*rotation.inv()).magnitude()
        speed, accel = (.44, 1.2) if mochi else (.36, .85)
        # The bread fold needs a gentler acceleration when it is still leaving the tray.
        minimum = max(minimum, .8)
        duration = max(minimum, 1.875*distance/speed, np.sqrt(5.78*distance/accel),
                       1.875*angle/1.55, np.sqrt(5.78*angle/4.),
                       np.max(np.abs(velocity))/1.7, np.sqrt(np.max(np.abs(acceleration))/5.5))
        steps = max(1, int(np.ceil(duration*self.hz)))
        initial_fingers = self.values[self.fingers].copy()
        for fraction in np.linspace(0., 1., steps+1)[1:]:
            u = fraction**3 * (10 + fraction*(-15 + 6*fraction))
            self.values[self.arm] = smooth(u)
            if fingers is not None:
                self.values[self.fingers] = initial_fingers + u*(fingers-initial_fingers)
            self.ctrl.assign(self.values)
            yield
            check()

    def arc_is_clear(self, path, body, blocked, fingers):
        smooth = self.transfer_spline(path)
        samples = smooth(np.linspace(0., 1., 2*len(path.x)+1)[1:])
        return self.swept_clear(samples, body, blocked, fingers)

    def attachment(self, body):
        address = self.model.jnt_qposadr[self.model.body(body.id).jntadr[0]]
        wrist, rotation = self.pose()
        return (address, rotation.inv().apply(body.xpos-wrist),
                rotation.inv()*Rotation.from_quat(body.xquat, scalar_first=True))

    def move_attachment(self, data, attachment):
        address, relative_pos, relative_rot = attachment
        mujoco.mj_kinematics(self.model, data)
        wrist_rotation = Rotation.from_quat(data.xquat[self.wrist_id], scalar_first=True)
        data.qpos[address:address+3] = data.xpos[self.wrist_id] + wrist_rotation.apply(relative_pos)
        data.qpos[address+3:address+7] = (wrist_rotation*relative_rot).as_quat(scalar_first=True)

    def advance_kinematics(self):
        # Only update commanded joints and rigidly attached geometry. No dynamics integration.
        data = self.data
        data.ctrl[:] = self.values[:self.model.nu]
        data.qpos[self.model.jnt_qposadr[self.joint_ids]] = data.ctrl
        if self.payload:
            self.move_attachment(data, self.grasp_transform)
        mujoco.mj_fwdPosition(self.model, data)

    def swept_clear(self, samples, body, blocked, fingers=None, *, finger_samples=None):
        probe = self.scratch
        probe.qpos[:] = self.data.qpos
        attachment = self.attachment(body) if body is not None else None
        finger_coords = self.model.jnt_qposadr[self.joint_ids[self.fingers]]
        initial_fingers = probe.qpos[finger_coords].copy()
        for i, q in enumerate(samples, 1):
            probe.qpos[self.coords] = q
            if fingers is not None:
                probe.qpos[finger_coords] = initial_fingers + i/len(samples)*(fingers-initial_fingers)
            elif finger_samples is not None:
                probe.qpos[finger_coords] = finger_samples[i-1]
            if attachment:
                self.move_attachment(probe, attachment)
            mujoco.mj_fwdPosition(self.model, probe)
            if blocked(probe):
                return False
        return True


class GraspLost(RuntimeError):
    """The package slipped after closing the hand."""


class GraspUnavailable(RuntimeError):
    pass


def lift_grasp(m, high, check, rise=.134):
    if high is not None:
        # Keep the actual pinch, including a stronger retry, until the wrapper clears the tray.
        yield from m.move(np.r_[m.arm, m.fingers], np.r_[high, m.values[m.fingers]], 1.7, check=check)
    else:
        wrist, rotation = m.pose()
        yield from m.wrist_move(wrist + [0., 0., rise], rotation, 1.7, check=check)


def grasp_target(m, target, reference, contacts, *, defer_lift=False, retry=False, neighbors=(),
                 multi=False, bread_pinch=PINCH):
    """Retarget the calibrated wrist poses, then verify the lift from contact and height."""
    mochi = target.startswith("mochi")
    body = m.data.body(target)
    m.interaction_target = target
    reference = np.asarray(reference)
    group = np.r_[m.arm, m.fingers]
    open_hand = MOCHI_OPEN if mochi else np.zeros(7)
    initial_z = body.xpos[2]
    names = [m.model.body(b).name for b in m.model.geom_bodyid]
    obstacles = np.array([name.startswith(("bread_", "mochi_")) and name != target for name in names])
    robot = np.array([name.startswith("deux_") for name in names])
    forbidden = (obstacles[:, None] & robot[None, :]) | (robot[:, None] & obstacles[None, :])
    coords = m.model.jnt_qposadr[m.joint_ids[group]]

    bag = np.array([name.startswith("bread_") for name in names])
    approach_forbidden = forbidden | (bag[:, None] & robot[None, :]) | (robot[:, None] & bag[None, :])

    def clear_path(*phases, approach_only=False):
        trial = copy(m)
        trial.values = m.values.copy()
        trial.values[group] = m.measured(group)
        trial.ctrl = SimpleNamespace(assign=lambda _: None)
        probe = m.scratch
        probe.qpos[:] = m.data.qpos
        for indices, target_values, duration, profile in phases:
            for frame, _ in enumerate(Motion.move(trial, indices, target_values, duration, **profile), 1):
                if frame % 4 and frame != np.ceil(duration * m.hz):
                    continue
                probe.qpos[coords] = trial.values[group]
                mujoco.mj_fwdPosition(m.model, probe)
                pairs = probe.contact.geom
                mask = approach_forbidden if approach_only else forbidden
                if np.any(mask[pairs[:, 0], pairs[:, 1]] & (probe.contact.dist <= 0)):
                    return False
        return True

    def touching():
        hands = contacts()
        if hands["left"] or set(hands["right"]) - {target}:
            raise GraspUnavailable(f"Unexpected contact while reaching for {target}: {hands}")
        return target in hands["right"]

    # Re-ground from the actual object pose before each attempt.
    failures = []
    candidates = grasp_mochi(neighbors) if mochi else grasp_bread(neighbors, multi)
    for angle, correction, overhead in candidates:
        anchor = body.xpos.copy()
        if abs(anchor[2] - initial_z) > .025:
            raise GraspLost(f"{target} moved off its pickup surface")
        turn = Rotation.from_euler("z", package_yaw(body) + np.deg2rad(angle))
        anchor[2] = reference[2]

        def goal(arm, lift):
            point, rotation = m.pose(arm, lift)
            return m.solve(anchor + correction + turn.apply(point-reference), turn*rotation, arm)

        try:
            grasp = goal(MOCHI_GRASP, -.102) if mochi else goal(ARM, -.154)
            if overhead:
                point, rotation = m.pose(grasp)
                hover = m.solve(point + [0., 0., .105], rotation, grasp)
            else:
                hover = goal(MOCHI_HOVER, -.102) if mochi else goal(ARM, -.015)
            high = None
            if mochi:
                try:
                    high = goal(MOCHI_HIGH, -.102)
                except RuntimeError:
                    point, rotation = m.pose(grasp)
                    high = m.solve(point + [0., -.065, .135], rotation, hover)
        except RuntimeError as exc:
            failures.append(str(exc))
            continue

        approach = (group, np.r_[hover, open_hand], 1.8 if mochi else 1.5,
                    {"bend": np.r_[MOCHI_REACH_CONTROL, open_hand]} if mochi and not overhead else {})

        def close_phases(grasp):
            if mochi:
                pinch = MOCHI_PINCH.copy()
                if retry:
                    pinch[3:] *= 1.02
                return [(group, np.r_[grasp, pinch], 1.22,
                         {"windows": np.repeat([[0., .50], [.64, 1.]], 7, axis=1)})]
            return [(m.arm, grasp, 1.6, {}), (m.fingers, bread_pinch, .95 if retry else .75, {})]

        # Fingers may touch the fold on descent, never on the way to the hover pose.
        if not mochi and (len(neighbors) or not clear_path(approach, approach_only=True)):
            for lift in ((.65, .95, .35) if multi and len(neighbors) else (.35, .65, .95)):
                bend = (m.values[group] + approach[1])*.5
                bend[:7] = np.clip(bend[:7]+lift*np.array([1., 0., .55, -.4, 0., 0., 0.]), *m.bounds)
                approach = (*approach[:3], {"bend": bend})
                if clear_path(approach, approach_only=True):
                    break
            else:
                failures.append("No clear overhead approach")
                continue
        if not clear_path(approach, *close_phases(grasp)):
            failures.append("approach blocked by another package")
            continue
        # A sensor-only plan cannot refresh a package pushed aside on the way to hover.
        m.interaction_target = target if mochi and not m.sensor_guided else None
        try:
            yield from m.move(*approach[:3], **approach[3], check=touching)
        except TrajectoryUnavailable as exc:
            if len(failures) >= 3 and str(exc) == failures[-1] == failures[-2]:
                break
            failures.append(str(exc))
            continue
        m.interaction_target = target
        # The target may have settled or moved during approach.
        anchor[:2] = body.xpos[:2]
        try:
            grasp = goal(MOCHI_GRASP, -.102) if mochi else goal(ARM, -.154)
        except RuntimeError as exc:
            failures.append(str(exc))
            continue
        phases = close_phases(grasp)
        if not clear_path(*phases):
            failures.append("descent blocked after refreshing the target pose")
            continue
        try:
            for indices, target_values, duration, profile in phases:
                if not mochi and indices is m.fingers and m.overlap:
                    m.overlap(.28)
                yield from m.move(indices, target_values, duration, **profile, check=touching)
        except TrajectoryUnavailable as exc:
            failures.append(str(exc))
            continue
        if m.plan_only:
            for _ in range(round(.18*m.hz)):
                yield
            m.grasp_transform = m.attachment(body)
            m.payload = target
            if mochi and m.planner_backend == "curobo":
                wrist, rotation = m.pose()
                yield from m.wrist_move(wrist + [0., 0., .040], rotation, .85)
            return high
        contact_frames = 0
        for _ in range(round(.4*m.hz)):
            yield
            contact_frames = contact_frames + 1 if touching() else 0
            if contact_frames >= round(.18*m.hz):
                break
        if contact_frames >= round(.18*m.hz):
            m.payload = target
            if defer_lift:
                if not mochi or m.planner_backend != "curobo":
                    return high
                wrist, rotation = m.pose()
                try:
                    yield from m.wrist_move(wrist + [0., 0., .040], rotation, .85, check=touching)
                except TrajectoryUnavailable:
                    yield from m.wrist_move(wrist + [-.012, 0., .040], rotation, .85, check=touching)
                if touching() and body.xpos[2]-initial_z >= .025:
                    return high
            else:
                yield from lift_grasp(m, high, touching)
                if touching() and body.xpos[2] - initial_z >= .08:
                    return
        failures.append("grasp did not maintain contact while clearing the tray")
        m.payload = None
        yield from m.move(m.fingers, open_hand, .6, check=touching)
        yield from m.move(m.arm, hover, 1., check=touching)
        for _ in range(round(.3*m.hz)):
            yield
    raise GraspUnavailable(f"Could not lift {target}: {'; '.join(failures)}")


def pickup_order(positions, *, mochi_first=False):
    """Keep the approach clear before applying the layout’s preferred pickup order."""
    from layout import Y as tray_y
    remaining = dict(positions)

    def priority(name):
        x, y, _ = remaining[name]
        blocked = any(u < x-.055 and abs(v-y) < .095 for u, v, _ in remaining.values())
        bags = [abs(v-y) for other, (u, v, _) in remaining.items()
                if other.startswith("bread") and u > x+.055 and abs(v-y) < .095]
        later = name.startswith("bread") if mochi_first else name.startswith("mochi")
        return blocked, y > tray_y + .065, later, min(bags, default=.095), y, x

    while remaining:
        target = min(remaining, key=priority)
        remaining.pop(target)
        yield target


def hand_contacts(sim, kinds):
    solver = sim.pipeline.solver
    result = {"left": set(), "right": set()}
    for contact in solver.mj_data.contact:
        if contact.dist > 0:
            continue
        a,b = [solver.mj_model.body(int(solver.mj_model.geom_bodyid[i])).name for i in contact.geom]
        for item, link in ((a,b),(b,a)):
            for side in result:
                if item in kinds and link.startswith(f"deux_{side}_hand_"):
                    result[side].add(item)
    return {side:sorted(items) for side,items in result.items()}


def pack(sim, session, targets, references, box_origin, contacts, clearance_z=None,
         *, held_motion=None, checkpoint=None, retry_targets=(), layout="default", sensor_guided=False,
         packed_poses=None):
    placements = {}
    events = getattr(session, "skill_events", None)

    def begin(skill, name=None):
        event = dict(skill=skill, target=name, success=False)
        if events is not None:
            events.append(event)
        return event

    motion = PackingMotion(sim, session) if held_motion is None else nullcontext(held_motion)
    with motion as m:
        m.sensor_guided = sensor_guided
        lookahead = packed_poses is not None and m.planner_backend == "curobo"
        box = np.array(box_origin, dtype=float)
        positions = {name: m.data.body(name).xpos.copy() for name in targets}
        floor = next(
            i for i in range(m.model.ngeom) if m.model.geom(i).name.startswith("bakery_box_floor_")
        )
        box[:2] = m.data.geom_xpos[floor, :2]
        floor_z = m.data.geom_xpos[floor, 2] + m.model.geom_size[floor, 2]
        # Positive Y is the tray-side column; positive X is the back of the box.
        columns = np.linspace(.150, -.150, 5)
        rows = (-.057, .069)
        if layout == "split_rows":
            # Keep the middle of each bag near a row center, leaving the other row free.
            rows = (-.067, .067)
            columns = (.150, .075, 0., -.075, -.120)
        elif layout == "left_strip":
            # Reserve the tray-side strip for mochi, with two bag columns to its right.
            columns = (.163, .047, -.110, -.075, .075)
            if packed_poses is not None:
                columns = (.163, .025, -.105, -.075, .075)
        grid = [box[:2] + [x, y] for y in columns for x in rows]
        multi = clearance_z is None and sum(n.startswith("bread") for n in targets) > 1
        home = np.array([-.55, .5, 0., -1.94, 0., 0., 0.])
        open_hand = m.panel.gripper.open_q.copy()

        plan_only = held_motion is None and m.plan_only

        def supported(body):
            if plan_only:
                return (body.name in placements or (packed_poses is not None and body.name in packed_poses)
                        or (body.name == m.payload and bottom(body) <= floor_z+.001))
            return any(floor in cp.geom and body.id in m.model.geom_bodyid[cp.geom] and cp.dist <= .001
                       for cp in m.data.contact)

        def points(body):
            return collision_points(m.model, m.data, body.id)

        def bottom(body):
            return points(body)[:, 2].min()

        edge = np.array([bakery_box.DEPTH, bakery_box.WIDTH])/2 - bakery_box.BOARD
        reservations = {}
        if layout != "joint":
            targets = list(pickup_order(positions, mochi_first=layout == "left_strip"))
        elif retry_targets and hasattr(session, "reserved"):
            # A grasp retry resumes mid-plan, after earlier packages have moved.
            reservations, half_sizes = session.reserved
            targets = list(reservations)
        else:
            half_sizes = {}
            for name in targets:
                item = m.data.body(name)
                upright = Rotation.from_euler("z", -package_yaw(item)).apply(points(item)-item.xpos)
                half_sizes[name] = np.abs(upright[:, :2]).max(axis=0)
            decision = begin("layout_order")
            reservations = plan_box_layout(positions, half_sizes, box, edge, keep_exit_clear=plan_only)
            decision["success"] = True
            session.reserved = reservations, half_sizes
            targets = list(reservations)
        # Reserve the original order first, then move completed items to their predicted poses.
        pending = list(targets)
        if packed_poses is not None:
            if not plan_only or not set(packed_poses) < set(targets):
                raise ValueError("Expected a partial sensor plan")
            for name, pose in packed_poses.items():
                address = m.model.jnt_qposadr[m.model.body(name).jntadr[0]]
                m.data.qpos[address:address+7] = pose
                pending.remove(name)
            mujoco.mj_fwdPosition(m.model, m.data)
        deferred = {}
        while pending:
            target = pending.pop(0)
            body = m.data.body(target)
            if supported(body):
                continue
            if held_motion is None and contacts(sim) != {"left": [], "right": []}:
                raise RuntimeError("Clear the hands or reset before packing")
            mochi = target.startswith("mochi")
            start = body.xpos.copy()
            missed = 0
            last_held = None

            def held():
                nonlocal missed, last_held
                if plan_only:
                    return
                touching = contacts(sim)
                wrist, orientation = m.pose()
                local = orientation.inv().apply(body.xpos-wrist)
                if target in touching["right"] and not touching["left"]:
                    missed = 0
                    last_held = local
                    return
                missed += 1
                if (touching["left"] or last_held is None or missed > round(.10*m.hz)
                        or np.linalg.norm(local-last_held) > .015):
                    raise GraspLost(f"Right-hand contact with {target} was lost: {touching}")

            remaining_rise = .134
            if held_motion is None:
                reference = references["mochi" if mochi else "bread"]
                if checkpoint:
                    checkpoint(target, placements)
                grasp = begin("grasp", target)
                try:
                    neighbors = [m.data.body(n).xpos[:2]-body.xpos[:2] for n in pending] if reservations else []
                    high = yield from grasp_target(
                        m, target, reference, lambda: contacts(sim), defer_lift=True,
                        retry=target in retry_targets, neighbors=neighbors, multi=multi,
                        bread_pinch=BAG_PINCH if lookahead else PINCH,
                    )
                except GraspUnavailable as exc:
                    if any(contacts(sim).values()):
                        raise
                    deferred[target] = str(exc)
                    pending.append(target)
                    if len(deferred) == len(pending):
                        raise GraspUnavailable("No reachable package: " + " | ".join(deferred.values())) from exc
                    continue
                held()
                grasp["success"] = True
                transfer_event = begin("transfer", target)
                if not mochi:
                    # Seat the bread fold under load before adding sideways acceleration.
                    wrist, rotation = m.pose()
                    initial_rise = .055
                    yield from m.wrist_move(wrist + [0., 0., initial_rise], rotation, .9, check=held)
                    remaining_rise -= m.pose()[0][2]-wrist[2]
                    if plan_only:
                        # Nominal swing about the fold, estimated from previous bag lifts.
                        address = m.grasp_transform[0]
                        tilt = Rotation.from_euler("y", -12, degrees=True)
                        pivot = body.xpos + [0., 0., .14]
                        m.data.qpos[address:address+3] = pivot + tilt.apply(body.xpos-pivot)
                        pose = Rotation.from_quat(body.xquat, scalar_first=True)
                        m.data.qpos[address+3:address+7] = (tilt*pose).as_quat(scalar_first=True)
                        mujoco.mj_fwdPosition(m.model, m.data)
                        m.grasp_transform = m.attachment(body)
            else:
                held()
                m.interaction_target = m.payload = target
                start[2] = box[2]
                transfer_event = begin("transfer", target)

            def raise_for_straight_transfer():
                if held_motion is None:
                    yield from lift_grasp(m, high, held, remaining_rise)
                if clearance_z is not None:
                    if held_motion is not None:
                        m.stage = "상자 위 높이까지 인양"
                    wrist, rotation = m.pose()
                    rise = max(0., clearance_z - bottom(body))
                    if held_motion is None:
                        yield from m.wrist_move(wrist + [0., 0., rise], rotation, 1.5, check=held)
                    elif rise:
                        for dx in (0., .025, .045, -.025):
                            goal = wrist + [dx, 0., rise]
                            try:
                                path = m.wrist_path(goal, rotation)
                                break
                            except RuntimeError:
                                if dx == -.025:
                                    raise
                        yield from m.wrist_move(goal, rotation, 1.5, check=held, path=path)
                    if bottom(body) < clearance_z - .010:
                        raise RuntimeError(f"{target} below transfer clearance")
                stable_frames = 0
                for _ in range(0 if plan_only else round(1.2*m.hz)):
                    yield
                    held()
                    velocity = m.data.cvel[body.id]
                    stationary = (np.linalg.norm(velocity[3:]) <= .010 and np.linalg.norm(velocity[:3]) <= .08)
                    stable_frames = stable_frames + 1 if stationary else 0
                    if stable_frames >= round(.22*m.hz):
                        break
                if body.xpos[2] - start[2] < .08:
                    raise RuntimeError(f"{target} did not clear the tray")

            geom_bodies = [m.model.body(i).name for i in m.model.geom_bodyid]
            fixtures = np.array([m.model.geom(i).name.startswith(("tray_", "bakery_box_"))
                                 for i in range(m.model.ngeom)])
            target_geoms = m.model.geom_bodyid == body.id
            moving = np.array([name.startswith("deux_") for name in geom_bodies]) | target_geoms
            others = np.array([name.startswith(("mochi_", "bread_")) for name in geom_bodies]) & ~target_geoms
            forbidden = moving[:, None] & (fixtures | others)[None, :]
            forbidden |= forbidden.T

            def arc_blocked(data):
                pairs = data.contact.geom
                return np.any(forbidden[pairs[:, 0], pairs[:, 1]] & (data.contact.dist < -.001))

            arc_fingers = MOCHI_HOLD if mochi and held_motion is None and m.planner_backend == "legacy" else None
            gap = PLACEMENT_GAP if mochi else .024

            def current_obstacles():
                return [footprint(points(m.data.body(name))) for name in targets
                        if name != target and supported(m.data.body(name))]

            single_bag_entry = lookahead and not multi and not mochi
            cells = grid
            if packed_poses is not None and not mochi:
                if layout == "left_strip":
                    cells = [box[:2]+[-.023, y] for y in (-.105, .025)] + grid
                elif layout == "default" and not multi and len(targets) >= 4:
                    cells = [box[:2]+[-.023, -.105]] + grid
            rejected_cells = set()
            if reservations:
                cells = [reservations[target], *grid]
                # Keep space for every item still on the tray during local IK adjustments.
                reserved = [(reservations[n], half_sizes[n]) for n in pending]

            def choose_placement(arc=False):
                wrist, rotation = m.pose()
                relative = body.xpos-wrist
                offsets = points(body)-body.xpos
                reference_z = body.xpos[2]
                if arc and held_motion is None:
                    if mochi:
                        lifted_wrist, lifted_rotation = m.pose(high)
                        lift_turn = lifted_rotation*rotation.inv()
                        relative = lift_turn.apply(relative)
                        offsets = lift_turn.apply(offsets)
                        rotation = lifted_rotation
                        reference_z = lifted_wrist[2] + relative[2]
                    else:
                        reference_z += remaining_rise
                over_z = max(start[2]+.135, reference_z)
                occupied = current_obstacles()
                # Recheck the customer's view using settled neighbors and future reservations.
                centers = {n: reservations[n] for n in pending} if reservations else {}
                sizes = {n: half_sizes[n] for n in pending} if reservations else {}
                for n in targets:
                    if n != target and supported(m.data.body(n)):
                        placed = points(m.data.body(n))[:, :2]
                        lo, hi = placed.min(axis=0), placed.max(axis=0)
                        centers[n], sizes[n] = (lo+hi)/2, (hi-lo)/2
                landing_z = floor_z - offsets[:, 2].min() + .006
                if mochi:
                    turns = [Rotation.from_euler("z", angle, degrees=True)
                             for angle in (0, -18, -35, -50, 18, 35)]
                else:
                    bag_pose = Rotation.from_matrix(body.xmat.reshape(3, 3))
                    yaw = np.arctan2(body.xmat[3], body.xmat[0])
                    align = round(yaw/(np.pi/2))*(np.pi/2)
                    angles = (0., np.pi/2, -np.pi/2, np.pi)
                    turns = [Rotation.from_euler("z", align+angle) * bag_pose.inv() for angle in angles]
                orientations = []
                for turn in turns:
                    turned = turn.apply(offsets)
                    outline = footprint(turned)
                    orientations.append((turn, outline, turn.apply(relative), turned[:, 2].min()))
                candidates = []
                for index, center in enumerate(cells):
                    if index in rejected_cells:
                        continue
                    shifts = ((0., 0.), (0., -.010), (0., .010)) if mochi else (
                        (0., 0.), (-.034, 0.), (.034, 0.), (0., -.024), (0., .024))
                    if mochi and clearance_z is None:
                        shifts += ((-.023, 0.), (.023, 0.), (0., .022), (0., -.022))
                    if single_bag_entry:
                        shifts += ((.034, .024),)
                    if multi and not mochi:
                        shifts += ((-.009, 0.), (-.009, -.024), (-.009, .024))
                    for shift in shifts:
                        xy = center + shift
                        for turn, outline, rotated_offset, bottom_offset in orientations:
                            lo_x, lo_y, hi_x, hi_y = outline.bounds
                            if (xy[0]+lo_x < box[0]-edge[0] or xy[0]+hi_x > box[0]+edge[0]
                                    or xy[1]+lo_y < box[1]-edge[1] or xy[1]+hi_y > box[1]+edge[1]):
                                continue
                            if (packed_poses is not None and layout == "left_strip" and not mochi
                                    and xy[0]+lo_x < box[0]-edge[0]+.025):
                                # Allow for bag swing as the hand lowers past the front rim.
                                continue
                            if single_bag_entry and not bag_entry_clear(
                                xy[0]+lo_x-(box[0]-edge[0]), xy[1]+lo_y-(box[1]-edge[1])
                            ):
                                continue
                            if reservations and any(
                                np.all(xy+[hi_x, hi_y]+.010 > center-size)
                                and np.all(xy+[lo_x, lo_y]-.010 < center+size)
                                for center, size in reserved
                            ):
                                continue
                            candidate = translate(outline, xoff=xy[0], yoff=xy[1])
                            if any(candidate.distance(other) < gap-.00001 for other in occupied):
                                continue
                            if clearance_z is None and (reservations or not pending):
                                centers[target] = xy + np.array([lo_x+hi_x, lo_y+hi_y])/2
                                sizes[target] = np.array([hi_x-lo_x, hi_y-lo_y])/2
                                if not customer_layout(centers, sizes):
                                    continue
                            orientation = turn*rotation
                            clearance_to_items = min((candidate.distance(other) for other in occupied), default=.10)
                            wall_room = min(xy[0]+lo_x-(box[0]-edge[0]), box[0]+edge[0]-(xy[0]+hi_x),
                                            xy[1]+lo_y-(box[1]-edge[1]), box[1]+edge[1]-(xy[1]+hi_y))
                            x, y = xy - box[:2]
                            room = min(clearance_to_items, wall_room)
                            if reservations:
                                rank = (np.linalg.norm(xy-reservations[target]), turn.magnitude())
                                if packed_poses is not None and mochi and m.planner_backend == "curobo":
                                    # Leave the extended index finger room to open along the back wall.
                                    rank = (max(0., x-.050), *rank)
                                if m.sensor_guided and m.planner_backend == "curobo" and not mochi:
                                    # A detour around the lid must leave room for the bag to swing.
                                    rank = (index != 0, -min(wall_room, .045) if index else 0., *rank)
                            elif clearance_z is not None:
                                # Leave room for the wrist on the robot-facing side as it descends.
                                rank = ((turn.magnitude(), np.linalg.norm(xy - (box[:2]+[.055, .075])))
                                        if mochi else (-min(room, .045), turn.magnitude(), index))
                            elif mochi:
                                rank = (index,)
                                if layout == "left_strip":
                                    rank = ((y < .145, x < 0, index) if packed_poses is not None else
                                            (xy[1] < box[1]+.160, x < 0, index))
                                elif multi and layout != "split_rows":
                                    rank = (x < 0, index)
                            elif layout == "split_rows":
                                rank = (y >= 0, abs(x) < .060, x < 0, abs(y+.090), -wall_room, turn.magnitude(), index)
                            elif layout == "left_strip" and packed_poses is not None:
                                rank = (abs(y+.105) > .012, abs(y-.025) > .012,
                                        abs(x+.023), -min(room, .045), turn.magnitude(), index)
                            elif layout == "left_strip":
                                rank = (abs(y+.110) > .012, abs(y-.047) > .012,
                                        -min(room, .025), turn.magnitude(), index)
                            elif multi:
                                rank = (y >= 0, abs(y) < .065, -min(room, .025), turn.magnitude(), index)
                            elif packed_poses is not None and len(targets) >= 4:
                                # Keep the inner row free for the third mochi.
                                rank = (y > -.075, -min(room, .040), abs(y+.105), turn.magnitude(), index)
                            else:
                                rank = (y >= 0, -min(room, .035), abs(y+.105), turn.magnitude(), index)
                            candidates.append((rank, index, xy, orientation, rotated_offset, bottom_offset))
                candidates.sort(key=lambda candidate: candidate[0])
                for _, index, xy, orientation, rotated_offset, bottom_offset in (
                        candidates[:12] if arc else candidates):
                    for dz in ((0.,) if mochi else (.022, 0., .045)):
                        height = max(over_z, clearance_z-bottom_offset) if clearance_z is not None else over_z
                        if arc and clearance_z is None:
                            height = max(height, floor_z+bakery_box.HEIGHT+.008-bottom_offset)
                        transfer = np.r_[xy, height+dz]-rotated_offset
                        try:
                            seed = m.solve(transfer, orientation, m.measured(m.arm))
                        except RuntimeError:
                            continue
                        for clearance in ((0., .006) if mochi else (0., .018, .035)):
                            release = np.r_[xy, (landing_z if mochi else floor_z-bottom_offset+.008)+clearance]
                            try:
                                m.solve(release-rotated_offset, orientation, seed)
                            except RuntimeError:
                                continue
                            break
                        else:
                            continue
                        try:
                            path = m.wrist_path(transfer, orientation, lift_arc=arc)
                        except RuntimeError:
                            continue
                        if not arc or m.arc_is_clear(path, body, arc_blocked, arc_fingers):
                            return index, transfer, orientation, path, release
                if arc:
                    return None
                raise RuntimeError(f"No open, reachable box cell for {target} with room around it")

            needs_lift = held_motion is None or (clearance_z is not None and bottom(body) < clearance_z-.025)
            arc_plan = choose_placement(arc=True) if needs_lift else None
            if arc_plan is None:
                yield from raise_for_straight_transfer()

            def lower_mochi(landing, wrist, rotation, relative):
                if clearance_z is not None:
                    drop = wrist - [0., 0., bottom(body)-floor_z+.004]
                    yield from m.wrist_move(drop, rotation, 2., check=held, stop=lambda: supported(body))
                else:
                    landing[2] = floor_z + body.xpos[2] - bottom(body) + .005
                    path = m.wrist_path(landing-relative, rotation, position_tolerance=.012)
                    yield from m.wrist_move(landing-relative, rotation, 1.9, check=held, path=path,
                                            stop=lambda: supported(body) or bottom(body)-floor_z <= .007)

            for attempt in range(len(cells) + int(arc_plan is not None)):
                curved = attempt == 0 and arc_plan is not None
                cell, transfer, orientation, path, landing = arc_plan if curved else choose_placement()
                if held_motion is not None:
                    m.stage = "상자 위로 이동"
                def transfer_clear():
                    held()
                    if curved and arc_blocked(m.data):
                        raise RuntimeError(f"{target} or the hand contacted an obstacle during the lift-to-transfer arc")
                    if not curved and held_motion is not None and clearance_z is not None and bottom(body) < clearance_z-.010:
                        raise RuntimeError("Bag dipped below transfer clearance")
                try:
                    yield from m.transfer_object(
                        transfer, orientation, path, mochi, transfer_clear,
                        fingers=arc_fingers if curved else None, lift_arc=curved, adaptive=bool(reservations),
                    )
                except TrajectoryUnavailable:
                    if curved:
                        yield from raise_for_straight_transfer()
                    else:
                        rejected_cells.add(cell)
                    continue
                if curved and (body.xpos[2] - start[2] < .08
                               or clearance_z is not None and bottom(body) < clearance_z-.010):
                    raise RuntimeError(f"{target} did not reach transfer clearance")
                wrist, rotation = m.pose()
                relative = body.xpos-wrist
                # Contact during transport can move either the grasp or neighboring items.
                outline = footprint(points(body))
                dx, dy = landing[:2]-body.xpos[:2]
                below = translate(outline, xoff=dx, yoff=dy)
                x0, y0, x1, y1 = below.bounds
                inside = (x0 >= box[0]-edge[0] and x1 <= box[0]+edge[0]
                          and y0 >= box[1]-edge[1] and y1 <= box[1]+edge[1])
                if inside and all(below.distance(other) >= MIN_SETTLED_GAP+.006
                                  for other in current_obstacles()):
                    if held_motion is not None:
                        m.stage = "상자 바닥까지 하강"
                    transfer_event["success"] = True
                    place = begin("place", target)
                    try:
                        if mochi:
                            yield from lower_mochi(landing, wrist, rotation, relative)
                    except TrajectoryUnavailable:
                        transfer_event = begin("transfer", target)
                    else:
                        break
                rejected_cells.add(cell)
            else:
                raise RuntimeError(f"No clear box footprint for {target} after approaching")
            if mochi and clearance_z is not None:
                if not supported(body):
                    raise RuntimeError(f"{target} not supported before release")
            elif mochi:
                for _ in range(round(.3*m.hz)):
                    if supported(body) or bottom(body)-floor_z <= .012:
                        break
                    yield
                if bottom(body)-floor_z > .016:
                    wrist, rotation = m.pose()
                    shift = np.clip(box[:2]-body.xpos[:2], -.022, .022)
                    yield from m.wrist_move(
                        wrist + [*shift, -.008], rotation, .65, check=held,
                        stop=lambda: supported(body) or bottom(body)-floor_z <= .007,
                    )
                if bottom(body)-floor_z > .016:
                    raise RuntimeError(f"{target} could not be lowered close enough to the box floor")
            else:
                # Straighten at an intermediate height above the clear landing cell.
                if body.xmat[8] < .985:
                    bag_pose = Rotation.from_matrix(body.xmat.reshape(3, 3))
                    yaw = np.arctan2(body.xmat[3], body.xmat[0])
                    correction = Rotation.from_euler("z", yaw) * bag_pose.inv()
                    center = np.r_[landing[:2], max(floor_z+.036, body.xpos[2]-.089)]
                    corrected_wrist = center-correction.apply(relative)
                    corrected_rotation = correction*rotation
                    path = m.wrist_path(corrected_wrist, corrected_rotation, position_tolerance=.014)
                    yield from m.wrist_move(corrected_wrist, corrected_rotation, 1.25, check=held, path=path)
                    wrist, rotation = m.pose()
                    relative = body.xpos-wrist
                # Keep supporting the fold until the base of the bag is on the floor.
                underneath = footprint(points(body))
                if any(underneath.distance(other) < MIN_SETTLED_GAP+.004 for other in current_obstacles()):
                    raise RuntimeError(f"The space below {target} shifted during alignment")
                drop = wrist-[0., 0., bottom(body)-floor_z+.005]
                path = m.wrist_path(drop, rotation, position_tolerance=.018)
                yield from m.wrist_move(drop, rotation, 2., check=held, path=path,
                                        stop=lambda: supported(body))
                for _ in range(6 if clearance_z is not None else 1):
                    if supported(body):
                        break
                    wrist, rotation = m.pose()
                    distance = np.clip(bottom(body)-floor_z+.004, .006, .018)
                    drop = wrist-[0., 0., distance]
                    path = m.wrist_path(drop, rotation, position_tolerance=.008)
                    yield from m.wrist_move(drop, rotation, .55, check=held, path=path,
                                            stop=lambda: supported(body))
                if not supported(body):
                    raise RuntimeError(f"{target} bottom is {bottom(body)-floor_z:.4f} m above box floor")
                if held_motion is not None:
                    m.stage = "바닥에 놓고 손 열기"
                yield from m.move(m.fingers[:3], open_hand[:3], .48)
            yield from m.move(m.fingers, MOCHI_OPEN if mochi else np.zeros(7), .85 if not mochi else .65)
            for _ in range(round(.35*m.hz)):
                yield
            if held_motion is None and m.overlap:
                # The guide settles for .35 s. Start retracting during the end of opening.
                m.overlap(.35 + .28, retract=True)
            if plan_only:
                # Leave the released package on the box floor for subsequent obstacle checks.
                address = m.grasp_transform[0]
                m.data.qpos[address+2] += floor_z - bottom(body)
                mujoco.mj_fwdPosition(m.model, m.data)
                placements[target] = landing.tolist()
            m.payload = None
            wrist, rotation = m.pose()
            if held_motion is not None:
                m.stage = "놓은 뒤 수직으로 손 빼기"
            if mochi and clearance_z is None:
                retreat = wrist + [-.08, 0., .17]
                try:
                    path = m.wrist_path(retreat, rotation)
                except RuntimeError:
                    retreat = wrist + [0., 0., .15]
                    path = m.wrist_path(retreat, rotation)
                try:
                    yield from m.wrist_move(retreat, rotation, 1.7, path=path)
                except TrajectoryUnavailable:
                    yield from m.wrist_move(wrist + [0., 0., .15], rotation, 1.6)
            else:
                # Retract vertically first so an open finger cannot hook the paper fold.
                yield from m.wrist_move(wrist+[0., 0., .15], rotation, 1.6)
            if held_motion is None and m.overlap:
                m.overlap(.4)
            yield from m.move(m.fingers, open_hand, .4)
            m.panel.grip_request = 0.
            for _ in range(round(2*m.hz)):
                if supported(body) and not contacts(sim)["right"]:
                    break
                yield
            else:
                raise RuntimeError(f"{target} did not settle inside the box at {body.xpos.round(3)}")
            place["success"] = True
            placements[target] = landing.tolist()
            m.interaction_target = None
            deferred.clear()
            if packed_poses is not None and pending:
                if body.xmat[8] < .90 and target.startswith("bread"):
                    raise RuntimeError(f"{target} tipped after release")
                return {"placement_targets_m": placements}

        # Each recorded episode ends after release and resets before the next pickup.
        if held_motion is None:
            try:
                yield from m.move(m.arm, home, 1.7)
            except TrajectoryUnavailable:
                wrist, rotation = m.pose()
                yield from m.wrist_move(wrist + [0., 0., .06], rotation, .6)
                yield from m.move(m.arm, home, 1.7)
        for _ in range(round(.4*m.hz)):
            yield
        if not all(supported(m.data.body(name)) for name in targets):
            raise RuntimeError("One or more packed items lost contact with the box floor")
        for name in targets:
            if (name.startswith("bread") or clearance_z is not None) and m.data.body(name).xmat[8] < .90:
                raise RuntimeError(f"{name} tipped after release")
        gaps = settled_gaps(m.model, m.data, targets)
        for first, second, gap in gaps:
            if gap < MIN_SETTLED_GAP:
                raise RuntimeError(f"{first} and {second} settled only {gap*1000:.1f} mm apart")
    return {"packed": list(targets), "placement_targets_m": placements,
            "minimum_gap_mm": round(min(g for _, _, g in gaps)*1000, 1) if gaps else None}

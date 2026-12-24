"""Fixed-base, right-hand pick and place for variable tray loads."""
from contextlib import nullcontext
from itertools import combinations

import mujoco
import numpy as np
from scipy.interpolate import PchipInterpolator
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation, Slerp
from shapely.affinity import translate
from shapely.geometry import MultiPoint

from assets import bakery_box
from motion_primitives import Motion
from pickup import ARM, PINCH, MOCHI_GRASP, MOCHI_HIGH, MOCHI_HOLD, MOCHI_HOVER, MOCHI_OPEN, MOCHI_PINCH, MOCHI_REACH_CONTROL


MIN_SETTLED_GAP = .004
PLACEMENT_GAP = .016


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
        self.configure_ik()

    def configure_ik(self):
        joints = self.joint_ids[self.arm]
        self.coords = self.model.jnt_qposadr[joints]
        self.bounds = self.model.jnt_range[joints].T
        self.lift_coord = self.model.jnt_qposadr[self.joint_ids[self.axes[0]]]
        self.scratch = mujoco.MjData(self.model)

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

    def wrist_path(self, point, orientation, position_tolerance=.008):
        start, start_orientation = self.pose()
        turn = Slerp([0., 1.], Rotation.concatenate((start_orientation, orientation)))
        count = max(2, int(np.ceil(np.linalg.norm(point-start)/.035)))
        fractions = np.linspace(0., 1., count+1)
        goals = [self.measured(self.arm)]
        for fraction in fractions[1:]:
            goals.append(self.solve(start+(point-start)*fraction, turn(fraction), goals[-1],
                                    position_tolerance=max(.012, position_tolerance) if fraction < 1. else position_tolerance))
        return PchipInterpolator(fractions, goals)

    def wrist_move(self, point, orientation, seconds, check=None, path=None, stop=None):
        if path is None:
            path = self.wrist_path(point, orientation)
        duration = max(seconds, np.linalg.norm(point-self.pose()[0])/.18)
        for t in np.linspace(0., 1., max(2, round(duration*self.hz)+1))[1:]:
            self.values[self.arm] = path(t**3 * (10 + t*(-15 + 6*t)))
            self.ctrl.assign(self.values)
            yield
            if stop and stop():
                return
            if check:
                check()


def pickup_order(positions):
    """Prioritize mochi except when bread blocks its approach from the tray edge."""
    remaining = dict(positions)
    while remaining:
        mochi = next((name for name in remaining if name.startswith("mochi")), None)
        if mochi is None:
            target = next(iter(remaining))
        else:
            x, y, _ = remaining[mochi]
            target = next((name for name, (bx, by, _) in remaining.items()
                           if name.startswith("bread") and bx < x-.06 and abs(by-y) < .09), mochi)
        remaining.pop(target)
        yield target


def pack(sim, session, targets, references, box_origin, contacts, clearance_z=None,
         *, held_motion=None):
    motion = PackingMotion(sim, session) if held_motion is None else nullcontext(held_motion)
    with motion as m:
        box = np.asarray(box_origin)
        targets = list(pickup_order({name: m.data.body(name).xpos.copy() for name in targets}))
        # Positive Y is the tray-side column; positive X is the back of the box.
        columns = np.linspace(.150, -.150, 5)
        cells = [box[:2] + [x, y] for y in columns for x in (-.057, .069)]
        occupied_cells = set()
        floor = next(
            i for i in range(m.model.ngeom) if m.model.geom(i).name.startswith("bakery_box_floor_")
        )
        floor_z = m.data.geom_xpos[floor, 2] + m.model.geom_size[floor, 2]
        home = np.array([-.55, .5, 0., -1.94, 0., 0., 0.])
        open_hand = m.panel.gripper.open_q.copy()

        def supported(body):
            return any(floor in cp.geom and body.id in m.model.geom_bodyid[cp.geom] and cp.dist <= .001
                       for cp in m.data.contact)

        def points(body):
            return collision_points(m.model, m.data, body.id)

        def bottom(body):
            return points(body)[:, 2].min()

        for target in targets:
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
                    raise RuntimeError(f"Right-hand contact with {target} was lost: {touching}")

            if held_motion is None:
                reference = np.asarray(references["mochi" if mochi else "bread"])
                offset = start-reference
                offset[2] = 0.

                if mochi:
                    def mochi_waypoint(arm, turn):
                        point, orientation = m.pose(arm, -.102)
                        return m.solve(reference + offset + turn.apply(point-reference), turn*orientation, arm)

                    for angle in (0, -16, 16, -32, 32):
                        turn = Rotation.from_euler("z", angle, degrees=True)
                        try:
                            hover, grasp, lift = [
                                mochi_waypoint(arm, turn) for arm in (MOCHI_HOVER, MOCHI_GRASP, MOCHI_HIGH)
                            ]
                        except RuntimeError:
                            continue
                        break
                    else:
                        raise RuntimeError(f"No reachable right-hand approach to {target} at {start.round(3)}")
                    group = np.r_[m.arm, m.fingers]
                    yield from m.move(group, np.r_[hover, MOCHI_OPEN], 2.,
                                      bend=np.r_[MOCHI_REACH_CONTROL, MOCHI_OPEN])
                    yield from m.move(group, np.r_[grasp, MOCHI_PINCH], 1.22,
                                      windows=np.repeat([[0., .50], [.64, 1.]], 7, axis=1))
                    yield from m.move(group, np.r_[lift, MOCHI_HOLD], 1.7, check=held)
                else:
                    approach = m.translated(ARM, -.015, offset)
                    yield from m.move(m.arm, approach, 1.6)
                    offset[:2] = body.xpos[:2] - reference[:2]
                    grasp = m.translated(ARM, -.154, offset)
                    yield from m.move(m.arm, grasp, 1.8)
                    for _ in range(round(.5*m.hz)):
                        yield
                    yield from m.move(m.fingers, PINCH, .80)
                    for _ in range(round(.35*m.hz)):
                        yield
                    held()
                    wrist, rotation = m.pose()
                    yield from m.wrist_move(wrist + [0., 0., .134], rotation, 1.7, check=held)
            else:
                held()
                start[2] = box[2]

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
            for _ in range(round(1.2*m.hz)):
                yield
                held()
            if body.xpos[2] - start[2] < .08:
                raise RuntimeError(f"{target} did not clear the tray")
            over_z = max(start[2]+.135, body.xpos[2])
            gap = PLACEMENT_GAP if mochi else .024
            edge = np.array([bakery_box.DEPTH, bakery_box.WIDTH])/2 - bakery_box.BOARD

            def current_obstacles():
                return [footprint(points(m.data.body(name))) for name in targets
                        if name != target and supported(m.data.body(name))]

            def choose_placement():
                wrist, rotation = m.pose()
                relative = body.xpos-wrist
                offsets = points(body)-body.xpos
                occupied = current_obstacles()
                landing_z = floor_z + body.xpos[2] - bottom(body) + .006
                if mochi:
                    turns = [Rotation.from_euler("z", angle, degrees=True)
                             for angle in (0, -18, -35, -50, 18, 35)]
                else:
                    bag_pose = Rotation.from_matrix(body.xmat.reshape(3, 3))
                    yaw = np.arctan2(body.xmat[3], body.xmat[0])
                    align = round(yaw/(np.pi/2))*(np.pi/2)
                    turns = [Rotation.from_euler("z", align+angle) * bag_pose.inv()
                             for angle in (0., np.pi/2, -np.pi/2, np.pi)]
                orientations = []
                for turn in turns:
                    turned = turn.apply(offsets)
                    outline = footprint(turned)
                    orientations.append((turn, outline, turn.apply(relative), turned[:, 2].min()))
                candidates = []
                for index, center in enumerate(cells):
                    if index in occupied_cells:
                        continue
                    shifts = ((0., 0.), (0., -.010), (0., .010)) if mochi else (
                        (0., 0.), (-.034, 0.), (.034, 0.), (0., -.024), (0., .024))
                    for shift in shifts:
                        xy = center + shift
                        for turn, outline, rotated_offset, bottom_offset in orientations:
                            lo_x, lo_y, hi_x, hi_y = outline.bounds
                            if (xy[0]+lo_x < box[0]-edge[0] or xy[0]+hi_x > box[0]+edge[0]
                                    or xy[1]+lo_y < box[1]-edge[1] or xy[1]+hi_y > box[1]+edge[1]):
                                continue
                            candidate = translate(outline, xoff=xy[0], yoff=xy[1])
                            if any(candidate.distance(other) < gap-.00001 for other in occupied):
                                continue
                            orientation = turn*rotation
                            clearance_to_items = min((candidate.distance(other) for other in occupied), default=.10)
                            wall_room = min(xy[0]+lo_x-(box[0]-edge[0]), box[0]+edge[0]-(xy[0]+hi_x),
                                            xy[1]+lo_y-(box[1]-edge[1]), box[1]+edge[1]-(xy[1]+hi_y))
                            rank = (index,) if mochi and clearance_z is None else (
                                -min(clearance_to_items, wall_room, .045), turn.magnitude(), index)
                            if mochi and clearance_z is not None:
                                # Leave room for the wrist on the robot-facing side as it descends.
                                rank = (turn.magnitude(), np.linalg.norm(xy - (box[:2]+[.055, .075])))
                            candidates.append((rank, index, xy, orientation, rotated_offset, bottom_offset))
                for _, index, xy, orientation, rotated_offset, bottom_offset in sorted(
                        candidates, key=lambda candidate: candidate[0]):
                    for dz in ((0.,) if mochi else (.022, 0., .045)):
                        height = max(over_z, clearance_z-bottom_offset) if clearance_z is not None else over_z
                        transfer = np.r_[xy, height+dz]-rotated_offset
                        for clearance in ((0., .006) if mochi else (0., .018, .035)):
                            release = np.r_[xy, (landing_z if mochi else floor_z-bottom_offset+.008)+clearance]
                            try:
                                seed = m.solve(transfer, orientation, m.measured(m.arm))
                                m.solve(release-rotated_offset, orientation, seed)
                                path = m.wrist_path(transfer, orientation)
                            except RuntimeError:
                                continue
                            return index, transfer, orientation, path, release
                raise RuntimeError(f"No open, reachable box cell for {target} with room around it")

            for _ in range(len(cells)):
                cell, transfer, orientation, path, landing = choose_placement()
                if held_motion is not None:
                    m.stage = "상자 위로 이동"
                def transfer_clear():
                    held()
                    if held_motion is not None and bottom(body) < clearance_z-.010:
                        raise RuntimeError("Bag dipped below transfer clearance")
                yield from m.wrist_move(transfer, orientation, 2.2 if mochi else 3.5, check=transfer_clear, path=path)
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
                    break
                occupied_cells.add(cell)
            else:
                raise RuntimeError(f"No clear box footprint for {target} after approaching")
            if held_motion is not None:
                m.stage = "상자 바닥까지 하강"
            if mochi and clearance_z is not None:
                drop = wrist - [0., 0., bottom(body)-floor_z+.004]
                yield from m.wrist_move(drop, rotation, 2., check=held, stop=lambda: supported(body))
                if not supported(body):
                    raise RuntimeError(f"{target} not supported before release")
            elif mochi:
                landing[2] = floor_z + body.xpos[2] - bottom(body) + .005
                yield from m.wrist_move(landing-relative, rotation, 1.9, check=held,
                                        stop=lambda: supported(body) or bottom(body)-floor_z <= .007)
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
            wrist, rotation = m.pose()
            if held_motion is not None:
                m.stage = "놓은 뒤 수직으로 손 빼기"
            if mochi and clearance_z is None:
                # Clear the box rim and leave the hand ready for the next pickup.
                yield from m.wrist_move(wrist + [-.08, 0., .17], rotation, 1.7)
            else:
                # Retract vertically first so an open finger cannot hook the paper fold.
                yield from m.wrist_move(wrist+[0., 0., .15], rotation, 1.6)
            yield from m.move(m.fingers, open_hand, .4)
            m.panel.grip_request = 0.
            for _ in range(round(2*m.hz)):
                if supported(body) and not contacts(sim)["right"]:
                    break
                yield
            else:
                raise RuntimeError(f"{target} did not settle inside the box at {body.xpos.round(3)}")
            occupied_cells.add(cell)

        # Each recorded episode ends after release and resets before the next pickup.
        if held_motion is None:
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
    return {"packed": list(targets), "minimum_gap_mm": round(min(g for _, _, g in gaps)*1000, 1) if gaps else None}

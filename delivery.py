"""Run an order continuously and verify the settled contents of the tray."""
from collections import Counter

import mujoco
import numpy as np


def tray_items(sim, kinds, tray, hand_contacts):
    solver = sim.pipeline.solver
    model, data = solver.mj_model, solver.mj_data
    floor = next(i for i in range(model.ngeom) if model.geom(i).name.startswith("tray_floor_"))
    held = set().union(*hand_contacts(sim).values()) if hand_contacts else set()
    supported = set()
    edges = []
    for c in data.contact:
        if c.dist > 0 or abs(c.frame[2]) < .65:
            continue
        a, b = map(int, c.geom)
        lower, upper = (a, b) if c.frame[2] > 0 else (b, a)
        name = model.body(model.geom_bodyid[upper]).name
        if name in kinds:
            edges.append((None if lower == floor else model.body(model.geom_bodyid[lower]).name, name))
    angle = np.deg2rad(tray[2])
    axes = np.array([[np.cos(angle), np.sin(angle)], [-np.sin(angle), np.cos(angle)]])
    for _ in kinds:
        for base, item in edges:
            pos = data.body(item).xipos
            inside = np.all(abs(axes @ (pos[:2] - tray[:2])) < [.15, .10])
            if (base is None or base in supported) and inside and item not in held:
                supported.add(item)
    return supported


def delivery_session(sim, session, *, context):
    from functools import partial
    from motion_primitives import Motion
    from primitive_pick import pickup_actions
    from primitive_place import release, transport
    from shelf_perception import ShelfTracker

    kinds, tray = context["kinds"], context["tray"]
    hand_contacts = context["hand_contacts"]
    solver = sim.pipeline.solver
    data = solver.mj_data
    if sim.step_count == 0:
        solver._update_mjc_data(data, sim.model, sim.state)
        mujoco.mj_forward(solver.mj_model, data)
    completed = tray_items(sim, kinds, tray, hand_contacts)
    counts = context["counts"]
    def on_tray(names):
        return Counter(kinds[n] for n in names)

    snapshot = dict(counts=dict(counts), stock=Counter(kinds.values()), present=on_tray(completed))
    tracker = ShelfTracker()
    shelf_z = context["origin"][2] + context["height"]
    def item_actions(kind, side):
        actions = track = target = prior = None

        def detect():
            nonlocal actions, track
            wrist = data.body(f"deux_{side}_arm_hand").xpos
            positions = tracker.observe(sim, shelf_z)
            candidates = [track for track in positions if track.split("_")[0] == kind
                          and .44 < positions[track][0] - context["origin"][0] < .81]
            if not candidates:
                raise RuntimeError(f"No {kind} detected on the pickup shelf")
            if kind == "gopizza":
                # Approach an exposed front corner with space on the finger side.
                front = min(positions[t][0] for t in candidates)
                candidates = [t for t in candidates if positions[t][0] < front + .025]
            track = min(candidates, key=lambda t: np.linalg.norm(positions[t] - wrist))
            print(f"Picking up visual track {track} with {side} hand", flush=True)
            actions = pickup_actions(sim, session, side, track, context, kind=kind, position=positions[track])
            return {"track": track, "side": side}

        def navigate():
            with Motion(sim, session, side) as motion:
                yield from actions[0](motion)

        def align():
            with Motion(sim, session, side) as motion:
                yield from actions[1](motion)

        def pick():
            nonlocal target
            with Motion(sim, session, side) as motion:
                target = yield from actions[2](motion)
            if target in completed or kinds.get(target) != kind or hand_contacts(sim)[side] != [target]:
                raise RuntimeError(f"Pickup did not retain a new {kind} for track {track}")
            tracker.retire(track)
            print(f"Verified grasp of {target} for visual track {track}", flush=True)
            return {"item": target}

        def carry():
            nonlocal prior
            with Motion(sim, session, side) as motion:
                prior = tray_items(sim, kinds, tray, hand_contacts)
                yield from transport(motion, side, target, context, prior)

        def place():
            with Motion(sim, session, side) as motion:
                yield from release(motion, side, target, context, prior)

        def verify():
            nonlocal completed
            required = completed | {target}
            now = tray_items(sim, kinds, tray, hand_contacts)
            for _ in range(round(2 * sim.pipeline.control_hz)):
                if required <= now:
                    break
                yield
                now = tray_items(sim, kinds, tray, hand_contacts)
            if not required <= now:
                raise RuntimeError(f"Delivery lost support or made no progress: {sorted(now)}")
            print(f"Tray supports {sorted(now)}", flush=True)
            completed = now
            return {"supported": sorted(now)}

        return dict(detect=detect, navigate=navigate, align=align, pick=pick,
                    transport=carry, place=place, verify=verify)

    def verify_order():
        interval = solver.update_data_interval
        try:
            solver.update_data_interval = 0
            stable = 0
            for _ in range(round(4 * sim.pipeline.control_hz)):
                yield
                supported = tray_items(sim, kinds, tray, hand_contacts)
                if supported != completed or on_tray(supported) != Counter(counts):
                    stable = 0
                    continue
                if stable == 0:
                    starts = {n: solver.mj_data.body(n).xpos.copy() for n in supported}
                if any(np.linalg.norm(solver.mj_data.body(n).xpos - pos) > .003 for n, pos in starts.items()):
                    stable = 0
                    continue
                stable += 1
                if stable >= round(sim.pipeline.control_hz):
                    break
            else:
                raise RuntimeError(f"Order did not settle on the tray: supported {sorted(supported)} of {sorted(kinds)}")
        finally:
            solver.update_data_interval = interval
        print(f"Delivered {len(completed)} items: {sorted(completed)}")
        return {"delivered": sorted(completed)}

    items = {}

    def action(step):
        if step == "verify_order":
            return partial(run_action, verify_order)
        phase, side, kind, number = step.split("/")
        key = (side, kind, number)
        if key not in items:
            items[key] = item_actions(kind, side)
        return partial(run_action, items[key][phase])

    return snapshot, action


def delivery_plan(sim, session, *, context):
    """Direct ctl play uses the same policy without a ROS client."""
    from ros2.composites import delivery_steps
    snapshot, action = delivery_session(sim, session, context=context)
    return {step: action(step) for step in delivery_steps(**snapshot)}


def deliver_order(sim, session, *, context):
    for action in delivery_plan(sim, session, context=context).values():
        yield from action(sim, session)


def run_action(action, sim, session):
    from inspect import isgenerator
    result = action()
    if isgenerator(result):
        return (yield from result)
    return result

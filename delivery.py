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


def deliver_order(sim, session, *, context):
    from primitive_pick import pickup
    from primitive_place import deposit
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
    stock = Counter(kinds.values())
    if any(k not in ("gopizza", "cola") or type(n) is not int or not 0 <= n <= min(4, stock[k])
           for k, n in counts.items()):
        raise ValueError(f"Invalid order {counts} for shelf stock {dict(stock)}")
    def on_tray(names):
        return Counter(kinds[n] for n in names)
    if on_tray(completed) - Counter(counts):
        raise RuntimeError("Tray already contains excess items")
    tracker = ShelfTracker()
    shelf_z = context["origin"][2] + context["height"]
    one_can_beside_stack = counts.get("cola") == 1 and sum(counts.values()) >= 3
    for kind in ("gopizza", "cola"):
        while on_tray(completed)[kind] < counts.get(kind, 0):
            cans_on_tray = sum(kinds[name] == "cola" for name in completed)
            side = "left" if kind == "gopizza" or one_can_beside_stack or cans_on_tray % 2 else "right"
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
            target = yield from pickup(sim, session, side, track, context, kind=kind, position=positions[track])
            if target in completed or kinds.get(target) != kind or hand_contacts(sim)[side] != [target]:
                raise RuntimeError(f"Pickup did not retain a new {kind} for track {track}")
            tracker.retire(track)
            print(f"Verified grasp of {target} for visual track {track}", flush=True)
            yield from deposit(sim, session, side, target, context)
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

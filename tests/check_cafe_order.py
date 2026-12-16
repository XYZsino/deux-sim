"""Check the full supported order range, including empty and full shelves."""
import json
from collections import Counter
from pathlib import Path
from unittest.mock import patch

import numpy as np

from cafe_order import sample_order

template = json.loads((Path(__file__).resolve().parents[1] / "order.json").read_text())
seen = set()
mixed_positions = []
for seed in range(500):
    order = sample_order(template, seed)
    assert order == sample_order(template, seed)
    assert order["tray"] == template["tray"]
    items = order["items"]
    assert len({item["id"] for item in items}) == len(items)
    assert Counter(item["kind"] for item in items) == Counter(order["counts"])
    if order["counts"] == {"gopizza": 1, "cola": 1}:
        mixed_positions.append({i["id"]: tuple(i["pose"][:2]) for i in items})
    for item in items:
        x, y = item["pose"][:2]
        half_x, half_y = (.045, .09) if item["kind"] == "gopizza" else (.033, .033)
        assert 5.55 <= x-half_x and x+half_x <= 5.855
        assert -11.105 <= y-half_y and y+half_y <= -9.005
    positions = sorted(item["pose"][1] for item in items)
    assert all(b-a > .20 for a, b in zip(positions, positions[1:]))
    seen.add(tuple(order["counts"].values()))
for name in ("cola", "gopizza"):
    assert len({p[name][0] for p in mixed_positions}) > 1
    assert max(p[name][1] for p in mixed_positions) - min(p[name][1] for p in mixed_positions) > 1.0
assert seen == {(a, b) for a in range(5) for b in range(5)}

# A stack resting on the tray counts. A can on the adjacent table is still outstanding.
import mujoco
from types import SimpleNamespace
from delivery import tray_items

model = mujoco.MjModel.from_xml_string("""<mujoco><worldbody>
    <geom name="tray_floor_0" type="box" pos="0 0 .01" size=".15 .10 .01"/>
    <geom name="table" type="plane" size="1 1 .01"/>
    <body name="gopizza" pos="0 0 .04"><freejoint/><geom type="box" size=".04 .04 .02"/></body>
    <body name="gopizza_2" pos="0 0 .08"><freejoint/><geom type="box" size=".04 .04 .02"/></body>
    <body name="deux_left_arm_hand" pos=".68 0 1"/>
    <body name="cola" pos=".3 0 .04"><freejoint/><geom type="cylinder" size=".02 .04"/></body>
</worldbody></mujoco>""")
data = mujoco.MjData(model)
for _ in range(300):
    mujoco.mj_step(model, data)
sim = SimpleNamespace(pipeline=SimpleNamespace(solver=SimpleNamespace(mj_model=model, mj_data=data)))
items = {"gopizza": "gopizza", "gopizza_2": "gopizza", "cola": "cola"}
assert tray_items(sim, items, [0, 0, 0], None) == {"gopizza", "gopizza_2"}
assert tray_items(sim, items, [0, 0, 0], lambda _: {"left": ["gopizza_2"]}) == {"gopizza"}

# A resumed order stops at the requested quantity even with more stock in the scene.
from delivery import deliver_order, delivery_plan
sim.step_count = 300
sim.pipeline.control_hz = 5
sim.pipeline.solver.update_data_interval = 1
context = dict(kinds=items, counts={"gopizza": 2, "cola": 0}, tray=[0, 0, 0],
               origin=[0, 0, 0], height=1., hand_contacts=lambda _: {"left": [], "right": []})
list(deliver_order(sim, None, context=context))

# The UI plan includes only missing items and never relabels a resumed order.
assert list(delivery_plan(sim, None, context=context)) == ["verify_order"]
context["counts"]["cola"] = 1
steps = delivery_plan(sim, None, context=context)
phases = ["detect", "navigate", "align", "pick", "transport", "place", "verify"]
assert list(steps) == [f"{phase}/left/cola/1" for phase in phases] + ["verify_order"]
# The nearest can to the wrist can be behind another one in the same row.
positions = {"cola": np.array([.66, 0., 1.]), "cola_2": np.array([.54, 0., 1.])}
with patch("shelf_perception.ShelfTracker.observe", return_value=positions), patch("primitive_pick.pickup_actions") as pick:
    actions = delivery_plan(sim, None, context=context)
    list(actions["detect/left/cola/1"](sim, None))
    assert pick.call_args.args[3] == "cola_2"

context["hand_contacts"] = lambda _: {"left": ["gopizza_2"], "right": []}
assert list(delivery_plan(sim, None, context=context))[:7] == [
    f"{phase}/left/gopizza/2" for phase in phases]

"""select_object finds an item by kind + world spot even when scan names swap, and pick follows it."""
from types import SimpleNamespace

import numpy as np

import controlled_tools as tools

context = dict(origin=(5.06, -10.055, .09))  # scene.py origin
for hand, side in (("left", 1), ("right", -1)):
    for object in ("cola", "gopizza"):
        spread = tools.grasp_distribution(context, hand, object)
        assert spread["demos"] == 100, spread
        assert abs(spread["mean"][0] - .62) < .01 and abs(spread["mean"][1] - side * .18) < .01, spread
        assert all(0 < w < .012 for w in spread["half_width"]), spread

# Two scans of the same shelf: the names swap, the world spots stay.
mean = tools.grasp_distribution(context, "left", "gopizza")["mean"]
scans = [{"gopizza": dict(kind="gopizza", world=[5.661, -8.7, 1.11], base=[.743, .195]),
          "gopizza_2": dict(kind="gopizza", world=[5.540, -8.7, 1.11], base=mean)},
         {"gopizza": dict(kind="gopizza", world=[5.539, -8.7, 1.11], base=mean),
          "gopizza_2": dict(kind="gopizza", world=[5.660, -8.7, 1.11], base=[.743, .195])}]
tools.scan_object = lambda sim, context, session=None: {"objects": scans[0]}
session = SimpleNamespace()

chosen = tools.select_object(None, session, context, "gopizza", 5.539, -8.700)
assert chosen["track"] == "gopizza_2" and chosen["moved_m"] < .002, chosen
assert chosen["hands"]["left"]["in_distribution"] and not chosen["hands"]["right"]["in_distribution"], chosen
assert session.selected_object == dict(object="gopizza", world=[5.540, -8.7, 1.11])

scans[0] = scans[1]  # pick rescans and sees the swapped names
track, position = tools._pick_target(None, context, "left", "gopizza", near=session.selected_object["world"])
assert track == "gopizza" and np.allclose(position[:2], [5.539, -8.7]), (track, position)

for x, y in ((5.60, -8.7), (5.54, -8.6)):  # nothing of that kind within 3 cm
    try:
        tools.select_object(None, session, context, "gopizza", x, y)
    except RuntimeError:
        continue
    raise AssertionError(f"selected an item far from ({x}, {y})")
try:
    tools.select_object(None, session, context, "cola", 5.539, -8.7)
except RuntimeError:
    pass
else:
    raise AssertionError("selected a cola that is not in the scan")
print("select_object ok")

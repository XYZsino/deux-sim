"""Packing decisions are independent of the model and controller."""
from itertools import combinations
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tray-pick"))
from collect_continuous import replan_strategy, retime_transfer
from packing import BAG_PINCH, GraspLost, GraspUnavailable, TrajectoryUnavailable, bag_entry_clear
from pickup import PINCH
from packing_skills import customer_layout, grasp_bread, grasp_mochi, plan_box_layout, select_pick_order


edge = np.array([.137, .217])
center = np.array([5.70, -10.547])
for bags, sweets in ((1, 1), (1, 2), (1, 3), (2, 1), (2, 2), (3, 1)):
    sizes = {f"bread_{i}": np.array([.051, .0645]) for i in range(bags)}
    sizes.update({f"mochi_{i}": np.array([.030, .039]) for i in range(sweets)})
    positions = {name: center + [(-1)**i*.055, .32+.12*(i//2)] for i, name in enumerate(sizes)}
    plan = plan_box_layout(positions, sizes, center, edge)
    assert plan.keys() == positions.keys()
    assert customer_layout(plan, sizes)
    for name, point in plan.items():
        assert np.all(np.abs(point-center)+sizes[name] <= edge-.005)
    for i, j in combinations(plan, 2):
        gap = .024 if i.startswith("bread") and j.startswith("bread") else .016
        assert max(np.abs(plan[i]-plan[j])-sizes[i]-sizes[j]) >= gap
    moved = plan_box_layout(positions, sizes, center+[0., -.025], edge)
    for point in moved.values():
        assert np.all(abs(point-center-[0., -.025]) < edge)

# Left/right separation uses package edges. A diagonal pair is not an aligned row.
dims = {"bread_1": (.051, .0645), "mochi_1": (.030, .039), "mochi_2": (.030, .039)}
display = {"bread_1": (0., -.075), "mochi_1": (-.060, .120), "mochi_2": (.060, .120)}
assert customer_layout(display, dims)
assert not customer_layout({**display, "mochi_2": (.060, -.16)}, dims)
assert not customer_layout({**display, "mochi_2": (.060, .080)}, dims)
assert not customer_layout({**display, "bread_1": (.0, .020)}, dims)
assert not customer_layout({**display, "mochi_2": (.130, .120)}, dims)
assert customer_layout({**display, "mochi_3": (.060, .025)},
                       {**dims, "mochi_3": (.030, .030)})

try:
    plan_box_layout(positions, sizes, center, edge/3)
except RuntimeError:
    pass
else:
    raise AssertionError("An undersized box must not get a partial plan")

goals = {"bread_1": (-.06, -.12), "bread_2": (.07, .08)}
for front, rear in (("bread_1", "bread_2"), ("bread_2", "bread_1")):
    _, order = select_pick_order({front: (-.06, .4), rear: (.06, .4)}, goals)
    assert order == (front, rear)

# Both approaches are open. Move the bag by the tray exit out of the way first.
_, order = select_pick_order({"bread_1": (.05, .39), "bread_2": (0., .57)},
                             {"bread_1": (-.02, -.105), "bread_2": (-.02, .05)})
assert order == ("bread_1", "bread_2")

# The rotated bag's lower edges must clear both walls, not just its center.
assert not bag_entry_clear(.137-.057-.0645, .217-.105-.051)
assert not bag_entry_clear(.080, .044)
assert bag_entry_clear(.137-.023-.0645, .217-.075-.051)
assert BAG_PINCH[2] > PINCH[2] and BAG_PINCH[3] < PINCH[3] and BAG_PINCH[5] > PINCH[5]
np.testing.assert_array_equal(BAG_PINCH[[0, 1, 4, 6]], PINCH[[0, 1, 4, 6]])
assert grasp_bread([(.11, .03)], True)[0] != grasp_bread([], True)[0]
assert grasp_mochi([(.05, .02)])[0][1][1] < 0 < grasp_mochi([(.05, -.02)])[0][1][1]
layouts = ["default", "split_rows", "left_strip"]
for error in (GraspLost(), GraspUnavailable()):
    assert replan_strategy(error, layouts) == "left_strip"
assert replan_strategy(TrajectoryUnavailable(), layouts) == "split_rows"
assert replan_strategy(GraspLost(), ["default"]) == "default"

# Check the entire cubic polynomial on each span, including both clamped ends.

time = np.linspace(0., 1., 500)
commands = np.column_stack((.1*np.sin(np.pi*time)**4, np.zeros_like(time)))
spline, samples = retime_transfer(commands, 50, (-1., 1.), [0])
assert len(samples) < len(commands)
np.testing.assert_allclose(samples[[0, -1]], commands[[0, -1]], atol=1e-12)
for degree, limit in enumerate((1.15, 3., 30.), 1):
    assert np.max(np.abs(spline.derivative(degree).c)) <= limit
assert retime_transfer(commands[::20], 50, (-1., 1.), [0]) is None

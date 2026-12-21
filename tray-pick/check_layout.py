from itertools import combinations
from pathlib import Path

import numpy as np
import trimesh

from assets import bakery_box
from layout import DEPTH, RIM, WIDTH, X, Y, arrange

assets = Path(__file__).resolve().parent / "assets"
sizes = {}
for kind, folder, visual in [
    ("mochi", "chapssaltteok_update", "*_update.obj"),
    ("bread", "breadbag_model_v6", "opaque_envelope.obj"),
]:
    root = (assets.parent.parent / "assets" if kind == "bread" else assets) / folder
    bounds = [trimesh.load(f, process=False).bounds for f in [*root.glob(visual), *root.glob("collision_*.obj")]]
    sizes[kind] = np.max(np.abs(bounds), axis=(0, 1))[[1, 0]]

counts = set()
for packing in (False, True):
    targets = set()
    for seed in range(1000):
        positions = arrange(str(seed), packing=packing)
        targets.add(next(iter(positions)).split("_")[0])
        bread = sum(n.startswith("bread") for n in positions)
        mochi = len(positions) - bread
        if packing:
            assert 1 <= bread and 1 <= mochi and bread + mochi <= 4
            counts.add((bread, mochi))
        else:
            assert bread == mochi == 4
        boxes = []
        for name, pos in positions.items():
            center = np.array(pos[:2]) - [X, Y]
            half = sizes[name.split("_")[0]]
            assert np.all(abs(center) + half < np.array([DEPTH, WIDTH])/2 - RIM), (packing, seed, name)
            boxes.append((center, half))
        for (a, ha), (b, hb) in combinations(boxes, 2):
            assert np.any(abs(a - b) > ha + hb), seed
    assert targets == ({"mochi"} if packing else {"bread", "mochi"})
assert counts == {(b, m) for b in range(1, 4) for m in range(1, 5-b)}
print("2,000 layouts passed, including all six mixed packing counts")

# Two rows, each holding two bread bags between two mochi.
packed = [(np.array([x, y]), sizes[kind])
          for x in (-.065, .065)
          for y, kind in ((-.176, "mochi"), (-.069, "bread"), (.069, "bread"), (.176, "mochi"))]
for center, half in packed:
    assert np.all(abs(center) + half < np.array([bakery_box.DEPTH, bakery_box.WIDTH])/2 - bakery_box.BOARD)
for (a, ha), (b, hb) in combinations(packed, 2):
    assert np.any(abs(a-b) > ha+hb)
print("Box fits four bread bags and four mochi")

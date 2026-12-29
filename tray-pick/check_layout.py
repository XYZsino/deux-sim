from collections import Counter, defaultdict
from itertools import combinations
from pathlib import Path

import numpy as np
import trimesh

from assets import bakery_box
from collection_plan import COLUMNS, HANDS, KINDS, PER_CONDITION, plan_episodes
from layout import DEPTH, RIM, WIDTH, X, Y, arrange
from packing import pickup_order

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
samples = defaultdict(list)
for packing in (False, True):
    targets = set()
    for seed in range(1000):
        yaws = {}
        positions = arrange(str(seed), packing=packing, yaws=yaws)
        repeated = {}
        assert positions == arrange(str(seed), packing=packing, yaws=repeated) and yaws == repeated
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
            kind = name.split("_")[0]
            half = sizes[kind]
            if packing:
                samples[kind].append([*center, yaws[name]])
                angle = np.deg2rad(abs(yaws[name]))
                half = np.cos(angle)*half + np.sin(angle)*half[::-1]
            assert np.all(abs(center) + half < np.array([DEPTH, WIDTH])/2 - RIM), (packing, seed, name)
            boxes.append((center, half))
        for (a, ha), (b, hb) in combinations(boxes, 2):
            assert np.any(abs(a - b) > ha + hb), seed
    assert targets == ({"mochi"} if packing else {"bread", "mochi"})
assert counts == {(b, m) for b in range(1, 4) for m in range(1, 5-b)}
for poses in samples.values():
    assert np.all(np.ptp(poses, axis=0) > [.095, .22, 6.])
assert list(pickup_order({"mochi_1": (X, Y, 0), "bread_1": (X, Y-.14, 0)}))[0] == "bread_1"
assert list(pickup_order({"mochi_1": (X-.06, Y, 0), "bread_1": (X+.06, Y, 0)}))[0] == "mochi_1"
assert list(pickup_order({"mochi_1": (X, Y-.15, 0), "bread_1": (X, Y+.12, 0)}))[0] == "mochi_1"
assert list(pickup_order({"mochi_1": (X, Y, 0), "bread_1": (X, Y-.14, 0)}, mochi_first=True))[0] == "mochi_1"
assert list(pickup_order({"bread_1": (X-.06, Y, 0), "mochi_1": (X+.06, Y, 0)}, mochi_first=True))[0] == "bread_1"
print("2,000 layouts passed, including yaw, clearance, pickup order and all six mixed packing counts")

# Two rows, each holding two bread bags between two mochi.
packed = [(np.array([x, y]), sizes[kind])
          for x in (-.065, .065)
          for y, kind in ((-.176, "mochi"), (-.069, "bread"), (.069, "bread"), (.176, "mochi"))]
for center, half in packed:
    assert np.all(abs(center) + half < np.array([bakery_box.DEPTH, bakery_box.WIDTH])/2 - bakery_box.BOARD)
for (a, ha), (b, hb) in combinations(packed, 2):
    assert np.any(abs(a-b) > ha+hb)
print("Box fits four bread bags and four mochi")


episodes = plan_episodes()
assert episodes == plan_episodes() and episodes != plan_episodes(1)
assert [e["episode_id"] for e in episodes] == list(range(1, 1801))
assert Counter((e["target_kind"], e["column"], e["hand"]) for e in episodes) == {
    (kind, column, hand): PER_CONDITION
    for kind in KINDS for column, hands in zip(COLUMNS, HANDS) for hand in hands
}
assert set(Counter((e["target_kind"], e["column"], e["hand"], len(e["positions"]))
                   for e in episodes).values()) == {56, 57}

by_layout = defaultdict(list)
instructions = defaultdict(set)
for episode in episodes:
    by_layout[episode["layout_id"]].append(episode)
    instructions[episode["target_kind"], episode["hand"]].add(episode["instruction"])
    slots, positions = episode["slots"], episode["positions"]
    assert set(positions) == set(filter(None, slots))
    counts = Counter(name.split("_")[0] for name in positions)
    assert set(counts) == set(KINDS) and max(counts.values()) <= 3 and 3 <= len(positions) <= 6
    assert counts[episode["target_kind"]] >= 2
    column = COLUMNS.index(episode["column"])
    kind = episode["target_kind"]
    assert slots[column] == episode["target"] and episode["target"].startswith(kind + "_")
    assert any(name and name.startswith(kind + "_") for name in slots[3:])
    boxes = []
    for i, name in enumerate(slots):
        if name is None:
            continue
        center = np.array(positions[name][:2]) - [X, Y]
        assert (center[0] < 0) == (i < 3)
        assert abs(center[1] - (.156, 0., -.156)[i % 3]) < .007
        half = sizes[name.split("_")[0]]
        assert np.all(abs(center) + half < np.array([DEPTH, WIDTH])/2 - RIM)
        boxes.append((center, half))
    for (a, ha), (b, hb) in combinations(boxes, 2):
        assert np.any(abs(a - b) > ha + hb + .010)
assert len(instructions) == 4 and all(len(values) == 1 for values in instructions.values())
assert any(len({e["target"] for e in group}) > 1 for group in by_layout.values())
for group in by_layout.values():
    assert all(e["positions"] == group[0]["positions"] and e["slots"] == group[0]["slots"] for e in group)
    for e in group:
        if e["column"] == "center":
            assert {other["hand"] for other in group if other["target"] == e["target"]} == {"left", "right"}
print(f"{len(episodes)} episodes across {len(by_layout)} layouts passed")

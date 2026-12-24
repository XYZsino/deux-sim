"""Build the reproducible schedule of target-conditioned tray episodes."""
import argparse
from itertools import product
import json
import random

from layout import FLOOR, X, Y, Z

KINDS = ("bread", "mochi")
OBJECT_TEXT = {"bread": "bread bag", "mochi": "rice cake"}
COLUMNS = ("left", "center", "right")
HANDS = (("left",), ("left", "right"), ("right",))
PER_CONDITION = 225


def plan_episodes(seed=0):
    rng = random.Random(seed)
    conditions = list(product(KINDS, range(len(COLUMNS))))
    patterns = {(count, kind, column): []
                for count in range(3, 7) for kind, column in conditions}
    for pattern in product((None, *KINDS), repeat=6):
        count = sum(item is not None for item in pattern)
        if not all(1 <= pattern.count(kind) <= 3 for kind in KINDS):
            continue
        for column, kind in enumerate(pattern[:3]):
            if kind is not None and kind in pattern[3:]:
                patterns[count, kind, column].append(pattern)

    episodes = []
    layout_id = 0
    counts = []
    for batch in range(3):
        sizes = [3 + (i + batch) % 4 for i in range(PER_CONDITION // 3)]
        rng.shuffle(sizes)
        counts.extend(sizes)
    for count in counts:
        rng.shuffle(conditions)
        layouts = []
        for kind, column in conditions:
            matches = [layout for layout in layouts
                       if layout["slots"][column] and layout["slots"][column].startswith(kind + "_")
                       and any(name and name.startswith(kind + "_") for name in layout["slots"][3:])]
            if matches:
                layout = rng.choice(matches)
            else:
                pattern = rng.choice(patterns[count, kind, column])
                names = {item: iter(rng.sample([f"{item}_{i}" for i in range(1, 4)], 3)) for item in KINDS}
                slots = [next(names[item]) if item else None for item in pattern]
                positions = {
                    name: (X + (-.057 if i < 3 else .057) + rng.uniform(-.001, .001),
                           Y + (.156, 0., -.156)[i % 3] + rng.uniform(-.006, .006),
                           Z + FLOOR + .001)
                    for i, name in enumerate(slots) if name is not None
                }
                layout_id += 1
                layout = {"layout_id": layout_id, "slots": slots, "positions": positions}
                layouts.append(layout)
            for hand in HANDS[column]:
                episodes.append({
                    "episode_id": len(episodes) + 1, "seed": seed, **layout,
                    "target": layout["slots"][column], "target_kind": kind,
                    "column": COLUMNS[column], "hand": hand,
                    "instruction": f"Pick up the {OBJECT_TEXT[kind]} with your {hand} hand.",
                })
    return episodes


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=0)
    for episode in plan_episodes(parser.parse_args().seed):
        print(json.dumps(episode))

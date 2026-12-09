"""Sample reproducible café orders on the pickup shelf."""
from copy import deepcopy
from random import Random


def sample_order(template, seed):
    rng = Random(seed)
    counts = {kind: rng.randrange(5) for kind in ("gopizza", "cola")}
    # Eight slots cover the pickup shelf. At maximum jitter, adjacent centers
    # are still 0.21 m apart for a pizza box with a 0.18 m footprint.
    shelf_slots = [(-10.055 + (i - 3.5) * .25) for i in range(8)]
    rng.shuffle(shelf_slots)
    items = []
    for kind, count in counts.items():
        originals = [item for item in template["items"] if item["kind"] == kind]
        for index in range(count):
            item = deepcopy(originals[index % len(originals)])
            x = rng.uniform(5.65, 5.72)
            y = shelf_slots.pop() + rng.uniform(-.02, .02)
            reference_y = min((o["pose"][1] for o in originals), key=lambda value: abs(value - y))
            item["pose"][:2] = [x, y]
            item["demo_y_offset"] = y - reference_y
            item["id"] = kind if index == 0 else f"{kind}_{index + 1}"
            items.append(item)
    return {**template, "id": f"random-{seed}", "seed": seed, "counts": counts, "items": items}

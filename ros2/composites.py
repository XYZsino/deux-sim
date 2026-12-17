"""Order policy shared by the manager and direct CLI replay. No simulator imports."""

PHASES = ("detect", "navigate", "align", "pick", "transport", "place", "verify")


def delivery_steps(counts, stock, present):
    kinds = ("gopizza", "cola")
    for quantities in (counts, stock, present):
        if not isinstance(quantities, dict) or any(
                k not in kinds or type(n) is not int or n < 0 for k, n in quantities.items()):
            raise ValueError("Invalid delivery snapshot")
    if any(n > min(4, stock.get(k, 0)) for k, n in counts.items()):
        raise ValueError(f"Invalid order {counts} for shelf stock {stock}")
    if any(n > counts.get(k, 0) for k, n in present.items()):
        raise RuntimeError("Tray already contains excess items")
    beside_stack = counts.get("cola") == 1 and sum(counts.values()) >= 3
    steps = []
    for kind in kinds:
        for i in range(present.get(kind, 0), counts.get(kind, 0)):
            side = "left" if kind == "gopizza" or beside_stack or i % 2 else "right"
            steps.extend(f"{phase}/{side}/{kind}/{i+1}" for phase in PHASES)
    return [*steps, "verify_order"]


def mochi_steps(items):
    if (not isinstance(items, list) or len(items) != 2 or items[0] == items[1]
            or not all(isinstance(n, str) and n.startswith("mochi_") and n.isidentifier() for n in items)):
        raise ValueError("Expected two distinct mochi on the shelf")
    # Approach the deeper slot with the left hand to clear the neighbouring stock.
    steps = [f"{phase}/{side}/{item}" for side, item in zip(("right", "left"), items)
             for phase in ("align_pick", "pick", "align_place", "place")]
    return [*steps, "verify_order"]

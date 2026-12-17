"""Verify order expansion without importing the simulator."""
from ros2.composites import delivery_steps, mochi_steps

stock = {"gopizza": 2, "cola": 2}
steps = delivery_steps(stock, stock, {"gopizza": 1})
assert len(steps) == 22 and steps[-1] == "verify_order"
assert steps[0::7] == ["detect/left/gopizza/2", "detect/right/cola/1", "detect/left/cola/2", "verify_order"]
assert delivery_steps({"gopizza": 2, "cola": 1}, stock, {"gopizza": 2})[0] == "detect/left/cola/1"
assert delivery_steps(stock, stock, stock) == ["verify_order"]
for counts, present in [({"cola": 3}, {}), ({"cola": 1}, stock), ({"cola": -1}, {})]:
    try:
        delivery_steps(counts, stock, present)
        raise AssertionError("Invalid order accepted")
    except (ValueError, RuntimeError):
        pass
print("Delivery expansion, tray resume and invalid stock passed.")


pair = ["mochi_caramel", "mochi_choco_banana"]
phases = ("align_pick", "pick", "align_place", "place")
assert mochi_steps(pair) == ([f"{phase}/right/mochi_caramel" for phase in phases]
                             + [f"{phase}/left/mochi_choco_banana" for phase in phases]
                             + ["verify_order"])
for invalid in ([], pair[:1], pair * 2, [pair[0]] * 2, ["cola", pair[1]], ["mochi_bad/id", pair[1]]):
    try:
        mochi_steps(invalid)
        raise AssertionError("Invalid mochi snapshot accepted")
    except ValueError:
        pass
print("Two distinct mochi and child sequence passed.")

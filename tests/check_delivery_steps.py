"""Verify order expansion without importing the simulator."""
from ros2.composites import delivery_steps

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

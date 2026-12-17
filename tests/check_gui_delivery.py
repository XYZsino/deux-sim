"""Run on a fresh dedicated simulator (default order or pass two expected mochi IDs) with its bridge and manager. Moves the robot."""
import json
from pathlib import Path
import sqlite3
import sys
import time

from robosimstudio_real2sim_agent.wire import request

run = Path(sys.argv[1]).resolve()
expected = sys.argv[2:]
if expected:
    from ros2.composites import mochi_steps
    children = mochi_steps(expected)
    name = "deliver_mochi"
else:
    name = "deliver_order"
    expected = ["cola", "cola_2", "gopizza", "gopizza_2"]
def inspect_scene(code):
    reply = request(run / "ctl.sock", dict(cmd="eval", code=code), timeout=8)
    assert reply["ok"], reply


db = sqlite3.connect((run / "behavior/plans.sqlite3").as_uri() + "?mode=ro", uri=True)
try:
    if name == "deliver_mochi":
        inspect_scene("""
pick_targets = {}
def record_pick(sim):
    step = (getattr(live, "remote_manager", None) or {}).get("step", "")
    if live.script and step.startswith("pick/"):
        pick_targets.setdefault(step, []).append(sim.pipeline.control.joint_target_q.numpy().copy())
sim.last_pre_step_hooks.append(record_pick)
""")
    reply = request(run / "ctl.sock", dict(cmd="play", name=name, gui=True), timeout=8)
    assert reply["ok"], reply
    plan_id = reply["plan_id"]
    start = time.monotonic()
    while True:
        row = db.execute("SELECT snapshot FROM plans WHERE plan=?", (plan_id,)).fetchone()
        if row:
            plan = json.loads(row[0])
            if plan["state"] not in ("pending", "running"):
                break
        assert time.monotonic() - start < (600 if row else 10), row or reply
        time.sleep(.5)
    assert plan["state"] == "succeeded", (plan.get("child_step"), plan["error"])
    assert plan["completed"] == 1
    if name == "deliver_mochi":
        assert plan["children"]["0"] == children
        inspect_scene(f"""
assert set(pick_targets) == {set(step for step in children if step.startswith("pick/"))!r}
for step, samples in pick_targets.items():
    side = step.split("/")[1]
    arm = live.session.arms[side].ik.arm_dofs
    sign = 1 if side == "right" else -1
    assert np.allclose(samples[0][arm], sign * package_tools.MOCHI_HOVER, atol=.01), "Align missed hover"
    assert np.allclose(samples[-1][arm], sign * package_tools.MOCHI_HIGH, atol=.01), "Pick missed lift"
    assert 1 < len(samples) <= 4 * sim.pipeline.control_hz, "Pick exceeded 4 seconds"
    assert not np.ptp(samples, axis=0)[:4].any(), "Base or lift moved during pick"
    assert np.isclose(samples[0][3], package_tools.MOCHI_LIFT)
""")
    else:
        assert len(plan["children"]["0"]) == 29
    assert plan["step_results"]["0"]["delivered"] == sorted(expected)
    events = db.execute("SELECT data FROM execution_events WHERE plan=? AND event='skill_child_succeeded' ORDER BY id",
                        (plan_id,))
    assert [json.loads(data)["child_step"] for data, in events] == plan["children"]["0"]
    print(f"{name} completed and verified {expected} on the tray.")
finally:
    db.close()
    if name == "deliver_mochi":
        inspect_scene("sim.last_pre_step_hooks.remove(record_pick)")

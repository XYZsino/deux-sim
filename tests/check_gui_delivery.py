"""Run on a fresh, dedicated 2+2 simulator with its bridge and manager. Moves the robot."""
import json
from pathlib import Path
import sqlite3
import sys
import time

from robosimstudio_real2sim_agent.wire import request

run = Path(sys.argv[1]).resolve()
db = sqlite3.connect((run / "behavior/plans.sqlite3").as_uri() + "?mode=ro", uri=True)
try:
    reply = request(run / "ctl.sock", dict(cmd="play", name="deliver_order", gui=True), timeout=8)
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
    assert plan["completed"] == 1 and len(plan["children"]["0"]) == 29
    assert plan["step_results"]["0"]["delivered"] == ["cola", "cola_2", "gopizza", "gopizza_2"]
    events = db.execute("SELECT data FROM execution_events WHERE plan=? AND event='skill_child_succeeded' ORDER BY id",
                        (plan_id,))
    assert [json.loads(data)["child_step"] for data, in events] == plan["children"]["0"]
    print("GUI delivery completed all 29 child steps and verified four items on the tray.")
finally:
    db.close()

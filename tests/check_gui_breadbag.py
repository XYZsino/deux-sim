"""Run with RUN_DIR and left/right on a fresh simulator with its manager."""
import ast
import json
from pathlib import Path
import sqlite3
import sys
import time

from robosimstudio_real2sim_agent.wire import request


run = Path(sys.argv[1]).resolve()
side = sys.argv[2]
kind = sys.argv[3] if len(sys.argv) > 3 else "breadbag"
assert kind in ("breadbag", "mochi_blueberry")
assert side in ("left", "right")
db = sqlite3.connect((run / "behavior/plans.sqlite3").as_uri() + "?mode=ro", uri=True)


def observe():
    reply = request(run / "ctl.sock", dict(cmd="eval", code=f"""
from delivery import tray_items
def observe_package():
    body = sim.pipeline.solver.mj_data.body("{kind}")
    return (hand_contacts(sim), body.xpos.tolist(),
            sorted(tray_items(sim, kinds, tray, hand_contacts)))
observe_package()
"""), timeout=5)
    assert reply["ok"], reply
    return ast.literal_eval(reply["value"])


def play(action):
    name = f"{action}/{side}/{kind}"
    start = time.monotonic()
    # The journal can commit success before the GUI receives its next idle heartbeat.
    while True:
        reply = request(run / "ctl.sock", dict(cmd="play", name=name, gui=True), timeout=5)
        if reply["ok"]:
            break
        assert reply["error"] in ("Executor busy.", "Independent manager busy or unavailable.") and time.monotonic() - start < 2, reply
        time.sleep(.1)
    while True:
        row = db.execute("SELECT snapshot FROM plans WHERE plan=?", (reply["plan_id"],)).fetchone()
        if row:
            plan = json.loads(row[0])
            if plan["state"] not in ("pending", "running"):
                assert plan["state"] == "succeeded", plan["error"]
                return
        assert time.monotonic() - start < (90 if row else 8), name
        time.sleep(.25)


try:
    hands, start, supported = observe()
    assert not any(hands.values()) and not supported and abs(start[2] - 1.11) < .005
    play("align_pick")
    play("pick")
    hands, lifted, _ = observe()
    assert hands[side] == [kind] and lifted[2] - start[2] > .08
    play("align_place")
    assert observe()[0][side] == [kind]
    play("place")
    hands, end, supported = observe()
    assert not any(hands.values()) and supported == [kind]
    print(f"{side} lifted {lifted[2]-start[2]:.3f} m and released on tray at {end}")
finally:
    db.close()

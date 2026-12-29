"""Check lookahead ownership, drift recovery and cancellation without CUDA or wall-clock timing."""
from concurrent.futures import Future
from pathlib import Path
import sqlite3
import sys
from tempfile import TemporaryDirectory
from threading import Event
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tray-pick"))
from packing_manager import PackingDriver, execute_items
from deux_execution import DeuxExecution
from plan_executor import sync_skill_list

names = ["deux_lift_joint"] + [f"deux_arm_r_joint{i}" for i in range(1, 8)] + ["wheel"]
model = SimpleNamespace(actuator_trnid=np.arange(9)[:, None], joint=lambda i: SimpleNamespace(name=names[i]))
targets = ["bread_1", "mochi_1", "mochi_2"]


class Worker:
    item_planner = SimpleNamespace(model=model, poses=[dict(kind=n.split("_")[0]) for n in targets])

    def __init__(self):
        self.calls = []

    def submit_item(self, token, snapshot):
        start, packed, poses = snapshot
        index = token[-1]
        assert index == len(packed) and set(packed) == set(targets[:index])
        name = targets[index]
        future, cancel = Future(), Event()
        self.calls.append((token, start, cancel))
        commands = np.stack([start, start+.01])
        future.set_result(dict(commands=commands, placements={name: [1, 2, 3]}, packed={**packed, name: []},
                               attempts=[], map={}, seconds=.01))
        return future, cancel


def setup():
    worker = Worker()
    joints = np.zeros(9)
    issued = []

    def play(commands, items):
        i = len(issued)
        assert items == [targets[i]]
        assert worker.calls[-1][0][-1] == min(i+1, len(targets)-1)
        np.testing.assert_allclose(joints[:8], commands[0, :8])
        issued.extend(items)
        yield
        joints[:] = commands[-1]
        joints[-1] += 4
        if i == 0:
            joints[2] += .07
        return None

    driver = PackingDriver(worker, lambda: joints.copy(), play, dict.fromkeys(targets), None, None,
                           dict(attempts=[], placements={}))
    return driver, issued


with TemporaryDirectory() as tmp, patch("packing_manager.pick_changed", return_value=False):
    driver, issued = setup()
    execute_items(driver, Path(tmp))
    assert issued == targets and [c[0][-1] for c in driver.worker.calls] == [0, 1, 1, 2]
    assert [i["replanned"] for i in driver.report["items"]] == [False, True, False]
    assert driver.report["manager"]["state"] == "succeeded"
    with sqlite3.connect(Path(tmp)/"plans.sqlite3") as db:
        assert db.execute("SELECT count(*) FROM execution_events WHERE event='item_ready'").fetchone()[0] == 3

with TemporaryDirectory() as tmp:
    driver, issued = setup()
    execution = DeuxExecution(driver, Path(tmp))
    manager = driver.manager = execution.manager
    assert sync_skill_list(manager, manager.episode, "deux", "p", 0, "execute_list", ["pack_item"]*3)[0]
    execution.tick()
    execution.tick()
    assert issued == targets[:1] and driver.next_plan is not None
    assert sync_skill_list(manager, manager.episode, "deux", "stop", 1, "clear_and_stop", [])[0]
    execution.tick()
    assert issued == targets[:1] and driver.next_plan is None and driver.worker.calls[-1][2].is_set()
    manager.db.close()

with TemporaryDirectory() as tmp, patch("packing_manager.pick_changed", side_effect=[True, False, False]), \
        patch("packing_manager.refresh_pick", return_value=dict(kind="mochi", xyz=[.01, 0, 0])):
    driver, issued = setup()
    execute_items(driver, Path(tmp))
    assert issued == targets and driver.sources["mochi_1"] == [.01, 0, 0]
    assert driver.report["items"][1]["replanned"]
    assert len(driver.worker.calls) == 4

print("Packing lookahead, joint drift, wheel isolation, journal and cancellation passed")

"""PYTHONPATH=.:ros2 .venv/bin/python tests/check_behavior_manager.py"""
from pathlib import Path
import os
import random
from tempfile import TemporaryDirectory
from unittest.mock import patch

from behavior_manager import heartbeat, manager, result
from plan_executor import status, submit, sync_skill_list

STEP = "align_pick/right/cola"


class Host:
    resets = 0
    sim = session = None

    def __init__(self, path=None):
        if path:
            self.run_dir = path
        self.script = []
        self.script_meta = {}
        self.starts = []
        self.fail = False
        self.serial = 0

    def routines(self):
        return {STEP: self.skill}

    def skill(self, sim, session, stopping):
        self.starts.append(self.plan_status["plan_id"])
        yield
        if self.fail:
            raise RuntimeError("grip lost")

    def start_script(self, gen, **kwargs):
        assert not self.script
        self.serial += 1
        self.script.append(gen)
        self.script_meta[id(gen)] = dict(serial=self.serial)
        return self.serial

    def stop_scripts(self, why):
        while self.script:
            self.script.pop().close()

    def tick(self):
        try:
            next(self.script[0])
        except StopIteration:
            self.script.pop()
        except Exception:
            self.script.pop()
            raise

    def sync(self, revision, stop=False, **kwargs):
        return sync_skill_list(self, manager(self).episode, "deux", f"p{revision}", revision,
                               "clear_and_stop" if stop else "execute_list",
                               [] if stop else [STEP], **kwargs)[0]


live = Host()
episode = manager(live).episode
assert submit(live, "A", [STEP])[0]
live.tick()
assert submit(live, "B", [STEP], "A")[0]
assert result(live, episode, "B")["state"] == "pending"
live.fail = True
try:
    live.tick()
    assert False
except RuntimeError as exc:
    assert str(exc) == "grip lost"
assert result(live, episode, "A")["state"] == "failed"
assert result(live, episode, "B")["state"] == "interrupted"
assert "interrupted" in submit(live, "B", [STEP], "A")[1]
assert not live.script

live = Host()
episode = manager(live).episode
assert live.sync(1)
live.tick()
assert live.sync(2) and live.sync(3)
assert result(live, episode, "p1")["state"] == "preempted"
assert result(live, episode, "p2")["state"] == "superseded"
assert live.sync(3) and not live.sync(2)
assert not sync_skill_list(live, episode, "deux", "other", 3, "execute_list", [STEP])[0]
assert not live.sync(4, deadline=0)
live.tick()
assert live.starts == ["p1", "p3"]
assert live.sync(4, stop=True) and not live.script
assert live.sync(4, stop=True) and not live.sync(3)
assert result(live, episode, "p3")["state"] == "interrupted"
live.resets += 1
assert not sync_skill_list(live, episode, "deux", "old", 5, "execute_list", [STEP])[0]
assert live.sync(1, skill_timeout_sec=1)
with patch("plan_executor.time.monotonic", side_effect=[0, 0, 2]):
    live.tick()
    try:
        live.tick()
        assert False
    except TimeoutError:
        assert status(live)["state"] == "failed"

with TemporaryDirectory() as directory:
    path = Path(directory)
    live = Host(path)
    assert live.sync(1)
    old = manager(live).episode
    manager(live).db.close()
    restarted = Host(path)
    assert heartbeat(restarted)["manager_state"] == "faulted"
    assert result(restarted, old, "p1")["state"] == "interrupted"
    assert not restarted.sync(2)
    manager(restarted).db.close()
    restarted = Host(path)
    assert not restarted.sync(2)
    restarted.resets += 1
    assert restarted.sync(1)
    manager(restarted).db.execute("PRAGMA query_only=ON")
    assert not restarted.sync(2, stop=True)
    assert not restarted.script and manager(restarted).fault

rng = random.Random(914)
live = Host()
revision = -1
for _ in range(100000):
    event = rng.randrange(6)
    if event < 2 and live.script:
        live.tick()
    elif event == 2:
        live.stop_scripts("reset")
        live.resets += 1
        revision = -1
    else:
        candidate = max(0, revision + rng.choice([-1, 0, 1, 2]))
        previous_serial = live.serial
        accepted = live.sync(candidate, stop=event == 3)
        if candidate > revision:
            assert accepted
            revision = candidate
        else:
            assert live.serial == previous_serial
    assert manager(live).revision == revision
    assert len(live.script) <= 1
    if live.script:
        assert status(live)["list_revision"] == revision
live.stop_scripts("test complete")


# A failed revision requires a fresh command and a valid physical snapshot.
live = Host()
live.sim = type("Scene", (), {"state_is_finite": lambda self: True})()
live.ns = {"hand_contacts": lambda sim: {"left": [], "right": ["cola"]}}
live.fail = True
assert live.sync(1)
live.tick()
try:
    live.tick()
    assert False
except RuntimeError:
    assert heartbeat(live)["manager_state"] == "recovering"
assert not submit(live, "legacy", [STEP])[0]
assert live.sync(2)
assert status(live)["initial_hand_contacts"]["right"] == ["cola"]
assert live.sync(3, stop=True)

# Use an on-disk journal across abrupt process exits, bypassing generator cleanup.
with TemporaryDirectory() as directory:
    path = Path(directory)
    for _ in range(100):
        pid = os.fork()
        if pid == 0:
            worker = Host(path)
            assert worker.sync(1)
            worker.tick()
            os._exit(0)
        assert os.waitpid(pid, 0)[1] == 0
        recovered = Host(path)
        assert heartbeat(recovered)["manager_state"] == "faulted"
        recovered.resets += 1
        assert heartbeat(recovered)["manager_state"] == "idle"
        manager(recovered).db.close()

live = Host()
for revision in range(10000):
    assert live.sync(revision)
    live.tick()
    live.tick()
    assert status(live)["state"] == "succeeded"
assert len(live.starts) == len(set(live.starts)) == 10000
print("Passed 100000 seeded events, 100 worker exits and 10000 sequential plans.")

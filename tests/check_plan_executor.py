from tool_catalog import TOOLS
from fake_execution import manager
from plan_executor import submit, status

first, second = "align_pick/right/cola", "pick/right/cola"
calls = []
def routine(sim, session, stopping=None):
    calls.append("started")
    yield
def fail(sim, session, stopping=None):
    raise RuntimeError("grip lost")
    yield
class Sim:
    script = []
    script_meta = {}
    sim = session = None
    def routines(self):
        return {first:routine, second:fail}
    def start_script(self, gen, **kw):
        self.script.append(gen)
        self.script_meta[id(gen)] = {"serial":len(self.script_meta)}
        return self.script_meta[id(gen)]["serial"]
live = Sim()
assert not submit(manager(live),"a",[first, "bad"])[0] and not calls
assert submit(manager(live),"a",[first,second,first])[0]
assert submit(manager(live),"a",[first,second,first])[0] and len(live.script)==1
assert not submit(manager(live),"b",[first])[0]
try: list(live.script.pop())
except RuntimeError: pass
assert status(manager(live))["completed"] == 1 and status(manager(live))["state"]=="failed" and calls==["started"]
assert submit(manager(live),"b",[first])[0]
list(live.script.pop())
assert status(manager(live))["state"]=="succeeded"
assert submit(manager(live),"c",[first])[0]
live.script.pop().close()
assert status(manager(live))["state"]=="interrupted"

# Replace a cooperative tool while it runs. Its remaining steps must never start.
from handoff import ToolStopped

def checkpoint(sim, session, stopping=None):
    calls.append("checkpoint")
    yield
    if stopping():
        raise ToolStopped()

live.ns = {"hand_contacts": lambda sim: {"left": [], "right": ["cola"]}}
live.routines = lambda: {first: checkpoint, second: routine}
assert submit(manager(live), "old", [first, first])[0]
running = live.script[0]
next(running)
assert not submit(manager(live), "new", [second], "stale")[0]
assert not submit(manager(live), "new", ["unknown"], "old")[0]
assert submit(manager(live), "new", [second], "old")[0]
assert status(manager(live))["state"] == "preempting"
assert not submit(manager(live), "third", [second], "old")[0]
assert submit(manager(live), "new", [second], "old")[0]
list(running)
live.script.pop()
assert calls.count("checkpoint") == 1
assert status(manager(live))["state"] == "succeeded"
assert status(manager(live))["previous"]["completed"] == 0
assert status(manager(live))["previous"]["hand_contacts"]["right"] == ["cola"]

# A composite grasp is one plan step, using the same arm and target in both phases.
from tool_catalog import bind_tools

phases = []
def pick(side, kind, align, sim, session, stopping=None):
    phases.append((side, kind, align))
    yield
    if stopping():
        raise ToolStopped()

bound = bind_tools(pick, fail, fail)
assert set(bound) == set(TOOLS) and len(bound) == 40
live.routines = lambda: bound
grasp = "grasp/right/cola"
assert submit(manager(live), "complete-grasp", [grasp])[0]
list(live.script.pop())
assert phases == [("right", "cola", True), ("right", "cola", False)]
assert status(manager(live))["completed"] == 1

phases.clear()
assert submit(manager(live), "stop-grasp", [grasp])[0]
running = live.script[0]
next(running)
assert submit(manager(live), "replace-grasp", ["align_pick/left/gopizza"], "stop-grasp")[0]
list(running)
live.script.pop()
assert phases == [("right", "cola", True), ("left", "gopizza", True)]
assert status(manager(live))["previous"]["completed"] == 0

# A plan owns one script across demonstrations, navigation and motion. Validate
# every step before accepting a replacement, and preserve generator return values.
import json
from unittest.mock import patch

import manipulation
from plan_executor import sync_skill_list
from behavior_manager import result

episode = manager(live).episode
nav = json.dumps(dict(skill="navigate_to", x=1, y=2, yaw=0))
grip = json.dumps(dict(skill="set_gripper", side="right", close=False))
invalid = [
    '{"skill":"unknown"}',
    '{"skill":"navigate_to","x":1,"y":2,"yaw":NaN}',
    '{"skill":"set_gripper","side":"left","close":1}',
    '{"skill":"execute_trajectory","side":"left","trajectory":[]}',
    '{"skill":"groot_pick","target":"cola","horizon":0}',
]
events = []


def motion(host, name, args):
    assert host is live and len(live.script) == 1
    try:
        events.append(name)
        yield
        return {"measured": [1, 2, 0]}
    finally:
        events.append("closed")


def sync(revision, steps):
    return sync_skill_list(manager(live), episode, "deux", f"mixed-{revision}", revision,
                           "execute_list" if steps else "clear_and_stop", steps, 60)[0]


def stop_scripts(reason):
    live.script.pop().close()


live.stop_scripts = stop_scripts
with patch.object(manipulation, "motion_routine", motion):
    assert sync(1, [first, nav, grip])
    for bad in invalid:
        assert not sync(2, [nav, bad])
    assert manager(live).revision == 1
    list(live.script[0])
    live.script.pop()
    assert events == ["navigate_to", "closed", "set_gripper", "closed"]
    saved = result(manager(live), episode, "mixed-1")
    assert saved["state"] == "succeeded" and saved["completed"] == 3
    assert saved["step_results"]["1"]["measured"] == [1, 2, 0]
    assert sync(2, [nav, grip])
    next(live.script[0])
    assert sync(3, [])
    assert events[-2:] == ["navigate_to", "closed"]
    assert result(manager(live), episode, "mixed-2")["state"] == "interrupted"

# A standalone GUI submission queues only the top-level request without creating a local manager.
import time
from deux_sim_io import submit_gui

remote = Sim()
remote.generation = remote.resets = 0
assert not submit_gui(remote, first)["ok"] and not hasattr(remote, "behavior")
remote.remote_manager = dict(state="idle", received=time.monotonic()-3, episode="e", revision=3)
assert not submit_gui(remote, first)["ok"]
remote.remote_manager["received"] = time.monotonic()
reply = submit_gui(remote, "deliver_order")
assert reply["ok"] and remote.remote_gui["plan_id"] == reply["plan_id"]
assert remote.remote_gui["steps"] == ["deliver_order"] and remote.remote_gui["revision"] == 3
assert not submit_gui(remote, first)["ok"] and not hasattr(remote, "behavior")

from types import SimpleNamespace
from robosimstudio_real2sim_agent.page import LiveSession, StudioSession

page = LiveSession.__new__(LiveSession)
page.host = remote
arm = SimpleNamespace(suspended=False)
page.arms = {"left": arm}
remote.remote_manager.update(state="running", composite=True, plan_id=reply["plan_id"], received=time.monotonic())
with patch.object(StudioSession, "tick", lambda self: self.steps_held() and arm.suspended):
    assert page.tick() and not arm.suspended
    remote.remote_manager["received"] -= 2
    assert not page.tick() and not arm.suspended

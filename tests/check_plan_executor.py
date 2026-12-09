from plan_executor import TOOLS, submit, status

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
assert not submit(live,"a",[first, "bad"])[0] and not calls
assert submit(live,"a",[first,second,first])[0]
assert submit(live,"a",[first,second,first])[0] and len(live.script)==1
assert not submit(live,"b",[first])[0]
try: list(live.script.pop())
except RuntimeError: pass
assert status(live)["completed"] == 1 and status(live)["state"]=="failed" and calls==["started"]
assert submit(live,"b",[first])[0]
list(live.script.pop())
assert status(live)["state"]=="succeeded"
assert submit(live,"c",[first])[0]
live.script.pop().close()
assert status(live)["state"]=="interrupted"

# Replace a cooperative tool while it runs. Its remaining steps must never start.
from handoff import ToolStopped

def checkpoint(sim, session, stopping=None):
    calls.append("checkpoint")
    yield
    if stopping():
        raise ToolStopped()

live.ns = {"hand_contacts": lambda sim: {"left": [], "right": ["cola"]}}
live.routines = lambda: {first: checkpoint, second: routine}
assert submit(live, "old", [first, first])[0]
running = live.script[0]
next(running)
assert not submit(live, "new", [second], "stale")[0]
assert not submit(live, "new", ["unknown"], "old")[0]
assert submit(live, "new", [second], "old")[0]
assert status(live)["state"] == "preempting"
assert not submit(live, "third", [second], "old")[0]
assert submit(live, "new", [second], "old")[0]
list(running)
live.script.pop()
assert calls.count("checkpoint") == 1
assert status(live)["state"] == "succeeded"
assert status(live)["previous"]["completed"] == 0
assert status(live)["previous"]["hand_contacts"]["right"] == ["cola"]

# A composite grasp is one plan step, using the same arm and target in both phases.
from tool_catalog import bind_tools

phases = []
def pick(side, kind, align, sim, session, stopping=None):
    phases.append((side, kind, align))
    yield
    if stopping():
        raise ToolStopped()

bound = bind_tools(pick, fail)
assert set(bound) == set(TOOLS) and len(bound) == 20
live.routines = lambda: bound
grasp = "grasp/right/cola"
assert submit(live, "complete-grasp", [grasp])[0]
list(live.script.pop())
assert phases == [("right", "cola", True), ("right", "cola", False)]
assert status(live)["completed"] == 1

phases.clear()
assert submit(live, "stop-grasp", [grasp])[0]
running = live.script[0]
next(running)
assert submit(live, "replace-grasp", ["align_pick/left/gopizza"], "stop-grasp")[0]
list(running)
live.script.pop()
assert phases == [("right", "cola", True), ("left", "gopizza", True)]
assert status(live)["previous"]["completed"] == 0

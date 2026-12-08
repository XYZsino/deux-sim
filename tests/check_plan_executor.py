from plan_executor import TOOLS, submit, status

first, second = list(TOOLS)[:2]
calls = []
def routine(sim, session):
    calls.append("started")
    yield
def fail(sim, session):
    raise RuntimeError("grip lost")
    yield
class Sim:
    script = []
    script_meta = {}
    sim = session = None
    def routines(self):
        return {TOOLS[first]:routine, TOOLS[second]:fail}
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

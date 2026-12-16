"""In-process test double for plan and journal checks without ROS."""
from functools import partial
from behavior_manager import BehaviorManager
from handoff import ToolStopped
from plan_executor import Handoff

from skill_runtime import bind


def manager(host):
    current = getattr(host, "controller", None)
    if not current or not current.execution.current():
        if current:
            current.db.close()
        host.controller = BehaviorManager(FakeExecution(host), getattr(host, "run_dir", None), reset=bool(current))
    return host.controller


class FakeExecution:
    def __init__(self, live):
        self.live = live
        self.scene = live.sim
        self.reset = getattr(live, "resets", 0)

    def current(self):
        return self.scene is self.live.sim and self.reset == getattr(self.live, "resets", 0)

    def prepare(self, steps, *, revision, gui):
        routines = self.live.routines()
        skills = [bind(step, routines, gui=gui) for step in steps]
        return [(skill.name, partial(self.run, skill, routines)) for skill in skills]

    def count(self):
        return len(self.live.script)

    def owns(self, serial):
        return any(self.live.script_meta.get(id(gen), {}).get("serial") == serial for gen in self.live.script)

    def start(self, routine, plan_id):
        return self.live.start_script(routine, name=f"Plan: {plan_id}", drives_page=True)

    def run(self, skill, routines, stopping):
        try:
            return (yield from skill.run(self.live, routines, stopping))
        except ToolStopped as exc:
            raise Handoff() from exc

    def contacts(self, *, recovery=False):
        if recovery and not self.live.sim.state_is_finite():
            raise RuntimeError("Invalid simulation state. Reset required.")
        return self.live.ns["hand_contacts"](self.live.sim)

    def stop(self, reason):
        self.live.stop_scripts(reason)

"""Run with PYTHONPATH=.:ros2 .venv/bin/python tests/check_behavior_dashboard.py."""
from pathlib import Path
from tempfile import TemporaryDirectory
import sqlite3

from fake_execution import manager
from dashboard import Monitor, read_history
from plan_executor import submit, submit_gui_steps, sync_skill_list


class Host:
    sim = session = None

    def __init__(self, directory):
        self.run_dir = directory
        self.script = []
        self.script_meta = {}

    def routines(self):
        return {"align_pick/right/cola": self.align, "deliver_order": self.delivery}

    def delivery(self, sim, session):
        yield

    def align(self, sim, session, stopping):
        yield

    def start_script(self, gen, **kwargs):
        self.script.append(gen)
        self.script_meta[id(gen)] = {"serial": 1}
        return 1

    def stop_scripts(self, reason):
        while self.script:
            self.script.pop().close()


with TemporaryDirectory() as folder:
    live = Host(Path(folder))
    path = live.run_dir / "plans.sqlite3"
    assert not read_history(path)["episodes"] and not path.exists()
    controller = manager(live)
    episode = controller.episode

    def start(revision):
        return sync_skill_list(manager(live), episode, "deux", str(revision), revision,
                               "execute_list", ["align_pick/right/cola"])[0]

    assert start(1)
    next(live.script[0])
    first = read_history(path, episode)
    assert [e["kind"] for e in first["events"]] == [
        "command_received", "plan_pending", "plan_registered", "plan_running", "skill_started"]
    cursor = first["events"][-1]["id"]
    assert start(1) and not read_history(path, episode, cursor)["events"]
    assert start(2)
    list(live.script.pop())
    more = read_history(path, episode, cursor)
    assert [e["kind"] for e in more["events"] if e["plan"] == "1"] == [
        "skill_preempted", "plan_preempted"]
    assert [e["kind"] for e in more["events"]][-2:] == ["skill_succeeded", "plan_succeeded"]
    assert [p["state"] for p in more["plans"]] == ["preempted", "succeeded"]
    assert not read_history(path, "unrelated")["events"]
    assert read_history(path)["episodes"][0]["count"] == 2

    delivery = {"detect/left/gopizza/1": live.delivery, "verify_order": live.delivery}
    live.routines = lambda: {**Host.routines(live), **delivery}
    assert submit_gui_steps(controller, "gui-1", list(delivery))[0]
    assert not submit_gui_steps(controller, "gui-busy", ["align_pick/right/cola"])[0]
    list(live.script.pop())
    history = read_history(path, episode)
    assert history["plans"][-1]["steps"] == list(delivery)
    assert [(e["kind"], e["step_index"]) for e in history["events"] if e["plan"] == "gui-1"
            and e["kind"].startswith("skill_")] == [
        ("skill_started", 0), ("skill_succeeded", 0), ("skill_started", 1), ("skill_succeeded", 1)]
    assert history["events"][-1]["kind"] == "plan_succeeded"
    assert controller.revision == 2
    # Handoff from plan-local steps to a tool in the scene catalog.
    live.ns = {"hand_contacts": lambda sim: {"left": [], "right": []}}
    assert submit_gui_steps(controller, "gui-2", list(delivery))[0]
    next(live.script[0])
    assert submit(manager(live), "replacement", ["align_pick/right/cola"], "gui-2")[0]
    list(live.script[0])
    live.script.pop()
    previous, replacement = read_history(path, episode)["plans"][-2:]
    assert previous["state"] == "preempted" and previous["completed"] == 1
    assert replacement["state"] == "succeeded"

    assert submit_gui_steps(controller, "gui-3", list(delivery))[0]
    next(live.script[0])
    assert start(3)
    assert not submit_gui_steps(controller, "gui-busy", list(delivery))[0]
    list(live.script.pop())
    assert [p["state"] for p in read_history(path, episode)["plans"][-2:]] == ["preempted", "succeeded"]

    # A rejected event insert must roll back its corresponding plan snapshot.
    controller.db.execute("""CREATE TRIGGER reject_event BEFORE INSERT ON execution_events
                            BEGIN SELECT RAISE(ABORT, 'unavailable'); END""")
    assert not start(4)
    assert controller.lookup(episode, "4") is None
    controller.db.execute("DROP TABLE execution_events")
    controller.db.close()
    old = read_history(path, episode)
    assert len(old["plans"]) == 7 and not old["events"]
    monitor = Monitor("test", live.run_dir / "dashboard.sqlite3")
    monitor.record_gap(episode, 10, 13)
    assert monitor.intervals(episode) == [(10, 13)]
    assert not monitor.intervals("another")
print("Dashboard journal, rollback, replay, legacy snapshots and heartbeat gaps passed.")

with TemporaryDirectory() as folder:
    live = Host(Path(folder))
    live.routines = lambda: {name: live.align for name in
                             ("grasp/right/cola", "align_pick/right/cola", "pick/right/cola")}
    controller = manager(live)
    assert submit_gui_steps(controller, "grasp", ["grasp/right/cola"])[0]
    next(live.script[0])
    path = live.run_dir / "plans.sqlite3"
    first = read_history(path, controller.episode)
    expanded, started = first["events"][-2:]
    assert expanded["kind"] == "skill_expanded"
    assert expanded["children"] == ["align_pick/right/cola", "pick/right/cola"]
    assert started["parent_skill_id"] == expanded["skill_id"]
    assert first["plans"][0]["child_step"] == expanded["children"][0]
    list(live.script.pop())
    more = read_history(path, controller.episode, started["id"])
    assert [(e["kind"], e["child_index"]) for e in more["events"] if e["kind"].startswith("skill_child_")] == [
        ("skill_child_succeeded", 0), ("skill_child_started", 1), ("skill_child_succeeded", 1)]
    assert more["plans"][0]["state"] == "succeeded" and more["plans"][0]["completed"] == 1
    controller.db.close()
print("Composite expansion and incremental child history passed.")

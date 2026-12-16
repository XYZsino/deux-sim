"""PYTHONPATH=ros2 python3 -S tests/check_deux_execution.py (no simulator or ROS)."""
import json
from pathlib import Path
import sys
import sqlite3
from tempfile import TemporaryDirectory
from unittest.mock import patch

from behavior_manager import heartbeat, result
from deux_execution import DeuxExecution
from plan_executor import submit, sync_skill_list


class Driver:
    def __init__(self):
        self.state = dict(mode="standby", teleop="off", feedback_fresh=True, control_owned=True,
                          hand_contacts={"left": [], "right": []})
        self.goal_pending = self.handoff = False
        self.durations = []
        self.result = None
        self.commands = []
        self.done = set()
        self.confirmed = True

    def status(self):
        return self.state

    def bind(self, step, *, gui, revision):
        from skill_runtime import bind
        skill = bind(step, {}, supported=("move_joints",))
        if revision is None or "lift_joint" in skill.args["joint_names"]:
            raise ValueError("Expected revisioned arm motion")
        return skill

    def start_skill(self, skill, plan_id):
        args = skill.args
        self.commands.append((args["joint_names"], args["positions"], args["seconds"]))
        return len(self.commands)

    def finished(self, goal):
        return goal in self.done

    def stop(self):
        self.commands.append("stop")
        return self.confirmed


def move(joint="arm_r_joint1", position=.1):
    return json.dumps(dict(skill="move_joints", side="right", joint_names=[joint],
                           positions=[position], seconds=2))


def sync(n, steps=None, timeout=0):
    steps = [move()] if steps is None else steps
    return sync_skill_list(robot.manager, robot.manager.episode, "deux", str(n), n,
                           "execute_list" if steps else "clear_and_stop", steps, timeout)[0]


def state(n):
    return result(robot.manager, robot.manager.episode, str(n))["state"]


with TemporaryDirectory() as directory:
    driver = Driver()
    robot = DeuxExecution(driver, Path(directory))
    assert not submit(robot.manager, "legacy", [move()])[0]
    for bad in [move("lift_joint"), move("arm_l_joint1"), move(position=float("nan")),
                "pick/right/cola", '{"skill":"move_to_pose"}']:
        assert not sync(1, [move(), bad])
    for key, value in [("teleop", "controller"), ("mode", "packing"), ("mode", "transitioning"),
                       ("control_owned", False), ("feedback_fresh", False)]:
        with patch.dict(driver.state, {key: value}):
            assert not sync(1)
    assert robot.manager.revision == -1 and not driver.commands
    assert sync(1) and sync(1) and state(1) == "pending"
    robot.tick()
    assert driver.commands == [(["arm_r_joint1"], [.1], 2)]
    assert not sync(2, [move("lift_joint")]) and state(1) == "running"
    driver.durations = [("policy_request", 123)]
    assert sync(2, [move(position=.2)]) and state(1) == "preempted"
    assert driver.commands[-1] == "stop"
    assert json.loads(robot.manager.db.execute(
        "SELECT data FROM execution_events WHERE event='policy_request' AND plan='1'").fetchone()[0])["duration_ms"] == 123
    driver.done.add(1)
    robot.tick()
    robot.tick()
    assert state(2) == "running" and driver.commands[-1][1] == [.2]
    driver.done.add(3)
    robot.tick()
    assert state(2) == "succeeded"
    assert sync(3)
    robot.tick()
    assert sync(4, []) and state(3) == "interrupted" and state(4) == "succeeded"
    assert sync(5)
    robot.tick()
    driver.durations = [("motion_planning", 34)]
    with patch.dict(driver.state, teleop="controller"):
        try:
            robot.tick()
            raise AssertionError("Teleop takeover ignored")
        except ValueError:
            assert driver.commands[-1] == "stop" and state(5) == "failed"
    assert robot.manager.db.execute(
        "SELECT count(*) FROM execution_events WHERE event='motion_planning' AND plan='5'").fetchone()[0] == 1
    assert sync(6, timeout=1)
    with patch("skill_runtime.time.monotonic", return_value=0):
        robot.tick()
    with patch("skill_runtime.time.monotonic", return_value=2):
        try:
            robot.tick()
            raise AssertionError("Missing timeout")
        except TimeoutError:
            assert driver.commands[-1] == "stop" and state(6) == "failed"
    assert sync(7)
    robot.tick()
    driver.confirmed = False
    assert not sync(8) and not sync(9)
    assert heartbeat(robot.manager)["manager_state"] == "faulted"
    assert not robot.count() and driver.commands[-1] == "stop"
    driver.confirmed = True
    robot.reset_after_inspection()
    assert sync(1)
    old = robot.manager.episode
    robot.manager.db.close()
    robot = DeuxExecution(driver, Path(directory))
    assert result(robot.manager, old, "1")["state"] == "interrupted" and not sync(1)
    robot.reset_after_inspection()
    assert robot.manager.episode != old and sync(1) and sync(2, [])
    assert sync(3, [move(), move(position=.3)])
    robot.tick()
    driver.done.add(len(driver.commands))
    robot.tick()
    assert driver.commands[-1][1] == [.3] and robot.manager.plan_status["completed"] == 1
    with patch.dict(driver.state, feedback_fresh=False):
        try:
            robot.tick()
            raise AssertionError("Stale feedback ignored")
        except ValueError:
            assert driver.commands[-1] == "stop" and state(3) == "failed"
    with patch.dict(driver.state, hand_contacts=None):
        assert not sync(4) and robot.manager.revision == 3
    robot.reset_after_inspection()
    assert sync(1)
    robot.tick()
    robot.manager.db.execute("PRAGMA query_only=ON")
    assert not sync(2)
    try:
        robot.tick()
        raise AssertionError("Journal failure ignored")
    except sqlite3.Error:
        assert not robot.count() and driver.commands[-1] == "stop"
    robot.manager.db.close()
    assert not {"mujoco", "numpy", "manipulation", "simulator_execution", "rclpy"} & sys.modules.keys()
print("DEUX offline driver, preemption, feedback loss, timeout, stop confirmation and recovery passed.")


class DeferredDriver(Driver):
    def start_skill(self, *args):
        self.goal_pending = True
        return super().start_skill(*args)

    def stop(self):
        if self.confirmed:
            self.goal_pending = False
        return super().stop()


with TemporaryDirectory() as directory:
    driver = DeferredDriver()
    robot = DeuxExecution(driver, Path(directory))
    assert sync(1)
    robot.tick()
    driver.confirmed = False
    assert sync(2) and state(1) == "preempting" and state(2) == "pending"
    robot.tick()
    assert sync(3) and state(2) == "superseded"
    assert sync(4, []) and state(3) == "superseded"
    assert not sync(5) and state(4) == "pending"
    robot.tick()
    assert len([cmd for cmd in driver.commands if cmd != "stop"]) == 1
    driver.confirmed = True
    robot.tick()
    assert state(1) == "interrupted" and state(4) == "succeeded"
    assert sync(5)
    robot.tick()
    assert sync(6)
    with patch.object(driver, "stop", side_effect=TimeoutError("unconfirmed")):
        try:
            robot.tick()
            raise AssertionError("Missing cancellation failure")
        except TimeoutError:
            assert state(6) == "interrupted" and not sync(7)
            assert heartbeat(robot.manager)["manager_state"] == "faulted"
    robot.manager.db.close()
print("Deferred cancellation, supersession, stop priority and unconfirmed termination passed.")


class CompositeDriver(Driver):
    def bind(self, step, *, gui, revision):
        from skill_runtime import bind
        from tool_catalog import TOOLS
        return bind(step, TOOLS)

    def start_skill(self, skill, plan_id):
        self.commands.append(skill.name)
        return len(self.commands)


def child_events(db, plan):
    return [(kind, json.loads(data)) for kind, data in db.execute(
        "SELECT event,data FROM execution_events WHERE plan=? AND event LIKE 'skill_child_%' ORDER BY id",
        (str(plan),))]


with TemporaryDirectory() as directory, TemporaryDirectory() as crash:
    driver = CompositeDriver()
    robot = DeuxExecution(driver, Path(directory))
    grasp = "grasp/right/cola"
    assert sync(1, [grasp, grasp], timeout=1)
    driver.done.update(range(1, 5))
    # Each child gets a fresh deadline, even if the parent exceeds one second.
    for i in range(5):
        with patch("skill_runtime.time.monotonic", return_value=i*.75):
            robot.tick()
    assert state(1) == "succeeded" and driver.commands == ["align_pick/right/cola", "pick/right/cola"]*2
    events = child_events(robot.manager.db, 1)
    assert len(events) == 8
    assert len({event["skill_id"] for _, event in events}) == 4
    assert len({event["parent_skill_id"] for _, event in events}) == 2
    assert sync(2, [grasp], timeout=1)
    with patch("skill_runtime.time.monotonic", return_value=10):
        robot.tick()
    with patch("skill_runtime.time.monotonic", return_value=12):
        try:
            robot.tick()
            raise AssertionError("Child timeout missing")
        except TimeoutError:
            assert state(2) == "failed" and driver.commands[-1] == "stop"
    assert child_events(robot.manager.db, 2)[-1][0] == "skill_child_failed"
    assert sync(3, [grasp])
    robot.tick()
    old = robot.manager.episode
    copy = sqlite3.connect(Path(crash) / "plans.sqlite3")
    robot.manager.db.backup(copy)
    copy.close()
    robot.stop("shutdown")
    robot.manager.db.close()
    robot = DeuxExecution(CompositeDriver(), Path(crash))
    assert result(robot.manager, old, "3")["state"] == "interrupted"
    events = child_events(robot.manager.db, 3)
    assert [kind for kind, _ in events] == ["skill_child_started", "skill_child_interrupted"]
    assert events[0][1]["skill_id"] == events[1][1]["skill_id"]
    assert not sync(4, [grasp]) and not robot.driver.commands
    robot.manager.db.close()
print("Composite identity, per-child timeout and interrupted child recovery passed.")

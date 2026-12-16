"""Run inside the ROS bridge with PYTHONPATH=/bridge. No ROS graph or motion."""
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import Mock, patch

from deux_execution import DeuxExecution
from manager_node import ManagerNode, RosSkills, RunSimSkill, GoalStatus


def check(session, *, active=False, fault="", goal=False, auto=False, state=None):
    with TemporaryDirectory() as directory:
        driver = Mock(goal_pending=goal, tool={"session": session, "running": {}})
        driver.status.return_value = dict(mode="standby", teleop="off", control_owned=True, feedback_fresh=True)
        driver.stop.return_value = True
        robot = DeuxExecution(driver, Path(directory))
        robot.manager.fault = fault
        robot.manager.plan_status = dict(state=state)
        old = robot.manager.episode
        if active:
            robot.start((i for i in ()), "test")
        node = SimpleNamespace(skills=driver, robot=robot, session=[42, 1, 0], recover=False)
        ManagerNode.tick(node)
        assert (robot.manager.episode != old) == auto
        assert bool(robot.manager.fault) != auto
        if fault:
            assert robot.manager.fault == fault
        robot.manager.db.close()


check([42, 2, 0], auto=True)
check([42, 1, 1], auto=True)
check([43, 2, 0])
check([42, 2, 0], active=True)
check([42, 2, 0], goal=True)
check([42, 2, 0], fault="journal fault")

check([42, 1, 1], state="failed", auto=True)
check([42, 1, 1], state="failed", goal=True)
check([42, 1, 1], state="failed", fault="unconfirmed")

for elapsed in (2.99, 3., 3.01):
    driver = RosSkills.__new__(RosSkills)
    driver.request = driver.handle = driver.outcome = Mock()
    driver.cancel_deadline = 3.
    driver.durations = []
    driver.outcome.result.return_value = SimpleNamespace(
        status=GoalStatus.STATUS_CANCELED,
        result=RunSimSkill.Result(durations_json='[["motion_planning", 42]]'))
    with patch("manager_node.time.monotonic", return_value=elapsed):
        try:
            assert driver.stop() and elapsed < 3
        except TimeoutError:
            assert elapsed >= 3
    assert not driver.goal_pending and driver.durations == [("motion_planning", 42)]
print("Session recovery and cancel deadline boundaries passed.")

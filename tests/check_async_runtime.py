"""Run with PYTHONPATH=.:ros2 .venv/bin/python tests/check_async_runtime.py."""
import os
import time
from types import SimpleNamespace
from unittest.mock import patch

from handoff import ToolStopped
import planner_worker
from skill_runtime import async_request


def fake_worker(pipe):
    while True:
        try:
            token, key, side, names, snapshot, goal = pipe.recv()
        except EOFError:
            return
        if goal == "exit":
            os._exit(3)
        if goal == "late":
            time.sleep(.2)
        if goal == "hang":
            time.sleep(20)
        if goal == "stale":
            token = "old"
        pipe.send((token, goal, None))


def drain(gen):
    until = time.monotonic() + 8
    while time.monotonic() < until:
        try:
            next(gen)
        except StopIteration as done:
            return done.value
        time.sleep(.005)
    raise AssertionError("Unresponsive supervisor")


def check():
    live = SimpleNamespace(sim=None, generation=1, resets=0)
    with async_request(live, "solve_ik", 1, None) as (_, _, validate):
        validate()
        assert not hasattr(live, "behavior")
    for field, value in (("remote_skill", 2), ("generation", 2), ("resets", 1)):
        with async_request(live, "test", 1, None) as (_, _, validate):
            setattr(live, field, value)
            try:
                validate()
                raise AssertionError(field)
            except ToolStopped:
                pass
        assert live.async_request is None

    from run_gr00t import live_request
    from unittest.mock import Mock
    socket = Mock()
    socket.poll.side_effect = [False, True]
    request = live_request(live, socket, lambda: False, "get_action")
    next(request)
    live.resets += 1
    with patch("run_gr00t.receive", return_value={"action": "old"}):
        try:
            next(request)
            raise AssertionError("Old episode returned an action")
        except ToolStopped:
            assert live.async_request is None

    worker = planner_worker.PlannerWorker()

    def request(goal, timeout=5):
        return worker.request("new", "key", "right", [], None, goal,
                              time.monotonic() + timeout, lambda: None)

    try:
        for goal in ("exit", "stale", "hang"):
            drain(request(None))
            try:
                drain(request(goal, .2 if goal == "hang" else 5))
                raise AssertionError(goal)
            except RuntimeError:
                assert worker.status()["planner_state"] == "failed"
        drain(request(None))
        process = worker.process
        gen = request("late")
        next(gen)
        until = time.monotonic() + 2
        while worker.phase != "planning":
            assert time.monotonic() < until
            time.sleep(.005)
        gen.close()
        drain(request(None))
        assert drain(request("fresh")) == "fresh"
        assert worker.process is process
    finally:
        worker.close()


if __name__ == "__main__":
    with patch.object(planner_worker, "_serve", fake_worker):
        check()
    print("Execution identity, worker exit, stale reply, deadline, cancellation and restart passed.")

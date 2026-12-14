"""Bind plan steps without starting a second simulator script."""
from dataclasses import dataclass
import json
import math
import time

from tool_catalog import TOOLS


FIELDS = {
    "navigate_to": {"x", "y", "yaw"},
    "set_gripper": {"side", "close"},
    "move_joints": {"side", "joint_names", "positions", "seconds"},
    "move_wrist": {"side", "target", "seconds"},
    "move_to_pose": {"side", "target"},
    "execute_trajectory": {"side", "trajectory"},
    "close_gripper": {"side"},
    "groot_pick": {"target", "steps", "horizon", "port"},
}


def number(value):
    return type(value) in (float, int) and math.isfinite(value)


@dataclass(frozen=True)
class Skill:
    name: str
    args: dict
    scene_routine: bool = False

    def run(self, live, routines, stopping):
        if self.scene_routine:
            return (yield from routines[self.name](live.sim, live.session))
        if self.name in TOOLS:
            return (yield from routines[self.name](live.sim, live.session, stopping=stopping))
        if self.name == "groot_pick":
            from run_gr00t import live_pick
            return (yield from live_pick(live, stopping=stopping, **self.args))
        from manipulation import motion_routine
        if self.name == "move_to_pose":
            from behavior_manager import record_duration
            started = time.perf_counter()
            try:
                routine = motion_routine(live, self.name, self.args)
            finally:
                record_duration(live, "motion_planning", started)
        else:
            routine = motion_routine(live, self.name, self.args)
        return (yield from routine)


def bind(step, routines, *, gui=False):
    if not isinstance(step, str):
        raise ValueError("Expected a tool ID or JSON string")
    if step in TOOLS and step in routines:
        return Skill(step, {})
    if gui and step in routines:
        return Skill(step, {}, scene_routine=True)
    if not step.lstrip().startswith("{"):
        raise ValueError(f"Unavailable tool: {step}")
    args = json.loads(step)
    name = args.pop("skill", None)
    if not isinstance(name, str) or name not in FIELDS:
        raise ValueError("Unknown skill")
    if name == "groot_pick":
        args.setdefault("port", 5555)
        args.setdefault("horizon", 10)
        args.setdefault("steps", 150)
    if set(args) != FIELDS[name]:
        raise ValueError(f"{name} expects {sorted(FIELDS[name])}")
    if "side" in args and args["side"] not in ("left", "right"):
        raise ValueError("Expected left or right")
    if "seconds" in args and not (number(args["seconds"]) and 0 < args["seconds"] <= 120):
        raise ValueError("Expected duration in (0,120] seconds")
    if name == "navigate_to" and not all(number(v) for v in args.values()):
        raise ValueError("Expected finite x, y and yaw")
    if name == "set_gripper" and type(args["close"]) is not bool:
        raise ValueError("Expected boolean close")
    if name == "move_joints":
        from manipulation import _arm_names
        names, positions = args["joint_names"], args["positions"]
        allowed = _arm_names(args["side"]) + ["lift_joint"]
        if (not isinstance(names, list) or not names or any(n not in allowed for n in names)
                or len(set(names)) != len(names) or not isinstance(positions, list)
                or len(positions) != len(names) or not all(map(number, positions))):
            raise ValueError("Expected distinct joint names and matching finite positions")
    if name in ("move_wrist", "move_to_pose"):
        from manipulation import _target
        _target(args["target"])
    if name == "execute_trajectory":
        from manipulation import trajectory_points
        trajectory_points(args["side"], args["trajectory"])
    if name == "groot_pick":
        if (not isinstance(args["target"], str) or not args["target"].startswith("cola")
                or not all(type(args[k]) is int for k in ("steps", "horizon", "port"))
                or not 1 <= args["port"] <= 65535 or args["steps"] < 1
                or not 1 <= args["horizon"] <= 30):
            raise ValueError("Expected a cola target, positive steps, horizon 1..30 and valid port")
    return Skill(name, args)


def execute(routine, timeout=0):
    """Forward yields and the final measured result, closing on timeout or cancellation."""
    if not timeout:
        return (yield from routine)
    deadline = time.monotonic() + timeout
    try:
        while time.monotonic() < deadline:
            try:
                value = next(routine)
            except StopIteration as done:
                if time.monotonic() < deadline:
                    return done.value
                break
            yield value
        raise TimeoutError("Skill timeout.")
    finally:
        routine.close()

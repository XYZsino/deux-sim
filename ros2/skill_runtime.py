"""Bind and expand plan steps in the manager. Run one simulator routine per skill goal."""
from dataclasses import dataclass
from contextlib import contextmanager
from uuid import uuid4
import json
import math
import time

from composites import delivery_steps, mochi_steps
from tool_catalog import TOOLS


FIELDS = {
    "navigate_to": {"x", "y", "yaw"},
    "set_gripper": {"side", "close"},
    "move_joints": {"side", "joint_names", "positions", "seconds"},
    "move_wrist": {"side", "target", "seconds"},
    "move_to_pose": {"side", "target"},
    "execute_trajectory": {"side", "trajectory"},
    "close_gripper": {"side"},
    "pick_vla": {"target", "steps", "horizon", "port", "refill_steps", "side"},
    # Planner-facing skills from controlled_tools: look (no motion) and act from where the base stands.
    "scan_object": set(),
    "get_hand_state": set(),
    "get_grasp_options": {"object", "track"},
    "select_object": {"object", "x", "y"},
    "move_to": {"dx", "dy", "dz"},
    "fold_arms": set(),
    "pick": {"hand", "object", "track"},
    "place": {"hand"},
}
CONTROLLED = {"scan_object", "get_hand_state", "get_grasp_options", "select_object", "move_to", "fold_arms",
              "pick", "place"}
CONTROLLED_OBJECTS = ("cola", "gopizza")  # primitive_pick.CALIBRATION keys


def arm_names(side):
    return [f"arm_{side[0]}_joint{i}" for i in range(1, 8)]


def number(value):
    return type(value) in (float, int) and math.isfinite(value)


def target_values(spec):
    pos = [spec["position"][k] for k in "xyz"]
    quat = [spec["orientation"][k] for k in "xyzw"]
    if not all(map(number, pos + quat)) or abs(math.hypot(*quat) - 1) > .00101:
        raise ValueError("Expected finite base_link position and unit xyzw quaternion")
    return pos, quat


def trajectory_points(side, traj):
    import numpy as np
    pts = traj["points"]
    header = traj.get("header", {})
    stamp = header.get("stamp", {})
    if header.get("frame_id", "") not in ("", "base_link") or any(stamp.values()):
        raise ValueError("Only relative trajectories in base_link are supported")
    if traj["joint_names"] != arm_names(side) or not 2 <= len(pts) <= 1000:
        raise ValueError("Expected 2..1000 waypoints in the selected arm's joint order")
    if any(p.get(k) for p in pts for k in ("velocities", "accelerations", "effort")):
        raise ValueError("Expected position-only trajectory")
    q = np.array([p["positions"] for p in pts])
    durations = [p["time_from_start"] for p in pts]
    if any(type(d["sec"]) is not int or type(d["nanosec"]) is not int
           or d["sec"] < 0 or not 0 <= d["nanosec"] < 10**9 for d in durations):
        raise ValueError("Waypoint times must be normalized, nonnegative durations")
    t = np.array([d["sec"] + d["nanosec"] * 1e-9 for d in durations])
    if (q.shape != (len(t), 7) or not np.isfinite(q).all() or
            t[0] != 0 or t[-1] > 120 or np.any(np.diff(t) <= 0) or
            np.any(abs(np.diff(q, axis=0)) > np.diff(t)[:, None] * 1.01)):
        raise ValueError("Invalid joint limits, timing or speed (maximum 1 rad/s)")

    return q, t


def _owner(live):
    return getattr(live, "remote_skill", None), live.generation, live.resets


@contextmanager
def async_request(live, kind, timeout, stopping):
    from handoff import ToolStopped

    owner = _owner(live)
    token = uuid4().hex
    started = time.monotonic()
    deadline = started + timeout
    live.async_request = dict(request_id=token, kind=kind, started=started)

    def check():
        if (not live.async_request or live.async_request["request_id"] != token
                or _owner(live) != owner or (stopping and stopping())):
            raise ToolStopped("Async request superseded")
        if time.monotonic() >= deadline:
            raise TimeoutError(f"{kind} deadline exceeded")

    try:
        check()
        yield token, deadline, check
    finally:
        if owner[0] is not None and owner == _owner(live):
            event = "policy_request" if kind.startswith("groot_") else "motion_planning"
            live.skill_durations.append((event, (time.monotonic() - started) * 1000))
        if live.async_request and live.async_request["request_id"] == token:
            live.async_request = None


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
        if self.name == "pick_vla":
            from run_gr00t import live_pick
            return (yield from live_pick(live, stopping=stopping, **self.args))
        if self.name in CONTROLLED:
            import controlled_tools as tools
            sim, session, context = live.sim, live.session, live.ns["delivery_context"]
            if self.name == "scan_object":
                return tools.scan_object(sim, context, session)
            if self.name == "get_hand_state":
                return tools.get_hand_state(sim, session)
            if self.name == "get_grasp_options":
                return tools.get_grasp_options(sim, session, context, **self.args)
            if self.name == "select_object":
                return tools.select_object(sim, session, context, **self.args)
            return (yield from getattr(tools, self.name)(sim, session, context, **self.args))
        from manipulation import motion_routine
        if self.name == "move_to_pose":
            return (yield from motion_routine(live, self.name, self.args, stopping))
        routine = motion_routine(live, self.name, self.args)
        return (yield from routine)


def bind(step, routines, *, gui=False, supported=FIELDS):
    if not isinstance(step, str):
        raise ValueError("Expected a tool ID or JSON string")
    if step in TOOLS and step in routines:
        return Skill(step, {})
    if gui and step in routines:
        return Skill(step, {}, scene_routine=True)
    if step in supported and not FIELDS[step]:
        # A JSON skill without arguments: the manager's start_skill sends it by bare name.
        return Skill(step, {})
    if not step.lstrip().startswith("{"):
        raise ValueError(f"Unavailable tool: {step}")
    args = json.loads(step)
    name = args.pop("skill", None)
    if not isinstance(name, str) or name not in supported:
        raise ValueError("Unknown skill")
    if name == "pick_vla":
        args.setdefault("target", None)  # None: the item and boxed image select_object left on the session
        args.setdefault("port", 5555)
        args.setdefault("horizon", None)
        args.setdefault("steps", 150)
        args.setdefault("refill_steps", None)
        args.setdefault("side", None)  # None: the hand nearer to the target, for a two-arm checkpoint
    if name in ("get_grasp_options", "pick"):
        args.setdefault("track", None)
    if name == "move_to":
        for k in ("dx", "dy", "dz"):
            args.setdefault(k, 0.)
    if set(args) != FIELDS[name]:
        raise ValueError(f"{name} expects {sorted(FIELDS[name])}")
    if "side" in args and args["side"] not in ("left", "right") and not (name == "pick_vla" and args["side"] is None):
        raise ValueError("Expected left or right")
    if "hand" in args and args["hand"] not in ("left", "right"):
        raise ValueError("Expected hand left or right")
    if "object" in args and args["object"] not in CONTROLLED_OBJECTS:
        raise ValueError(f"Expected object in {CONTROLLED_OBJECTS}")
    if "track" in args and not (args["track"] is None or isinstance(args["track"], str)):
        raise ValueError("Expected track id string or null")
    if name == "move_to" and not all(number(args[k]) for k in ("dx", "dy", "dz")):
        raise ValueError("Expected finite dx, dy and dz")
    if name == "select_object" and not (number(args["x"]) and number(args["y"])):
        raise ValueError("Expected finite world x and y")
    if "seconds" in args and not (number(args["seconds"]) and 0 < args["seconds"] <= 120):
        raise ValueError("Expected duration in (0,120] seconds")
    if name == "navigate_to" and not all(number(v) for v in args.values()):
        raise ValueError("Expected finite x, y and yaw")
    if name == "set_gripper" and type(args["close"]) is not bool:
        raise ValueError("Expected boolean close")
    if name == "move_joints":
        names, positions = args["joint_names"], args["positions"]
        allowed = arm_names(args["side"]) + ["lift_joint"]
        if (not isinstance(names, list) or not names or any(n not in allowed for n in names)
                or len(set(names)) != len(names) or not isinstance(positions, list)
                or len(positions) != len(names) or not all(map(number, positions))):
            raise ValueError("Expected distinct joint names and matching finite positions")
    if name in ("move_wrist", "move_to_pose"):
        target_values(args["target"])
    if name == "execute_trajectory":
        trajectory_points(args["side"], args["trajectory"])
    if name == "pick_vla":
        target = args["target"]
        if ((target is not None and not (isinstance(target, str) and target.startswith("cola")))
                or not all(type(args[k]) is int for k in ("steps", "port"))
                or not 1 <= args["port"] <= 65535 or args["steps"] < 1
                or (args["horizon"] is not None and (type(args["horizon"]) is not int or args["horizon"] < 1))
                or (args["refill_steps"] is not None and (type(args["refill_steps"]) is not int
                    or args["refill_steps"] < 0 or (args["horizon"] is not None and args["refill_steps"] >= args["horizon"])))):
            raise ValueError("Expected a cola target, positive steps, positive horizon and valid port")
    return Skill(name, args)


def execute(routine, timeout=0, live=None):
    """Forward yields and the final measured result, closing on timeout or cancellation."""
    if not timeout:
        return (yield from routine)
    deadline = time.monotonic() + timeout
    if live is not None:
        live.skill_deadline = deadline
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
        if live is not None:
            del live.skill_deadline
        routine.close()


class Handoff(Exception):
    """The current goal stopped at a tool checkpoint."""


def execute_step(controller, plan, start):
    name, timeout = plan["step"], plan["skill_timeout_sec"]

    def stopping():
        return controller.pending_plan is not None

    if name == "deliver_mochi":
        items = yield from execute(controller.execution.delivery_step("mochi_snapshot"), timeout, controller)
        names = mochi_steps(items)
    elif name == "deliver_order":
        snapshot = yield from execute(controller.execution.delivery_step("snapshot"), timeout, controller)
        if not isinstance(snapshot, dict) or set(snapshot) != {"counts", "stock", "present"}:
            raise ValueError("Missing delivery snapshot")
        names = delivery_steps(**snapshot)
    elif name.startswith("grasp/"):
        target = name.split("/", 1)[1]
        names = ["align_pick/" + target, "pick/" + target]
        jobs = controller.execution.prepare(names, revision=plan["list_revision"], gui=False)
    else:
        return (yield from execute(start(stopping), timeout, controller))

    key = str(plan["step_index"])
    plan.setdefault("children", {})[key] = names
    plan["child_completed"] = 0
    controller.save(plan, event="skill_expanded")
    for i, child in enumerate(names):
        if stopping():
            raise Handoff()
        plan.update(child_index=i, child_step=child)
        controller.save(plan, event="skill_child_started")
        routine = jobs[i][1](stopping) if name.startswith("grasp/") else controller.execution.delivery_step(child)
        result = yield from execute(routine, timeout, controller)
        if result is not None:
            plan.setdefault("child_results", {}).setdefault(key, {})[str(i)] = result
        del plan["child_index"], plan["child_step"]
        plan["child_completed"] = i + 1
        controller.save(plan, event="skill_child_succeeded")
    del plan["child_completed"]
    return result

"""Single-owner DEUX skill execution. No ROS publishers or hardware defaults."""
from functools import partial
from typing import Protocol
import time

from behavior_manager import BehaviorManager
from skill_runtime import Handoff, Skill


class SkillDriver(Protocol):
    """Nonblocking operations on the DEUX controller, serialized with tick()."""

    def status(self) -> dict:
        """Return /state/status plus control_owned, feedback_fresh and hand_contacts."""
        ...

    goal_pending: bool
    handoff: bool
    result: object
    durations: list

    def bind(self, step, *, gui, revision) -> Skill:
        """Reject unsupported commands before accepting a plan."""
        ...

    def start_skill(self, skill, plan_id):
        """Dispatch one validated skill and return its goal token. The controller checks physical limits."""
        ...

    def finished(self, goal) -> bool:
        """Return True on successful termination, including a checkpoint handoff. Raise on failure."""
        ...

    def stop(self) -> bool:
        """Cancel owned motion. True only when stopped and no late goal can start."""
        ...


class DeuxExecution:
    def __init__(self, driver: SkillDriver, run_dir):
        if run_dir is None:
            raise ValueError("DEUX requires a persistent journal directory")
        self.driver = driver
        self.run_dir = run_dir
        self.active = None
        self.serial = 0
        self.manager = BehaviorManager(self, run_dir)

    def _ready(self):
        try:
            state = self.driver.status()
        except Exception as exc:
            raise ValueError("DEUX status unavailable") from exc
        if (not isinstance(state, dict) or state.get("mode") != "standby" or state.get("teleop") != "off"
                or state.get("control_owned") is not True or state.get("feedback_fresh") is not True):
            seen = {k: state.get(k) for k in ("mode", "teleop", "control_owned", "feedback_fresh")} if isinstance(state, dict) else state
            raise ValueError(f"DEUX requires standby, teleop off, exclusive control and fresh feedback: {seen}")
        return state

    def prepare(self, steps, *, revision, gui):
        jobs = []
        for step in steps:
            skill = self.driver.bind(step, gui=gui, revision=revision)
            jobs.append((skill.name, partial(self._run, skill)))
        self._ready()
        return jobs

    def contacts(self, *, recovery):
        hands = self._ready().get("hand_contacts")
        if not isinstance(hands, dict) or not all(
            isinstance(hands.get(side), list) and all(isinstance(item, str) for item in hands[side])
            for side in ("left", "right")
        ):
            raise ValueError("Missing DEUX hand contact snapshot")
        return {side: hands[side].copy() for side in ("left", "right")}

    def count(self):
        return int(self.active is not None)

    def owns(self, serial):
        return self.active is not None and serial == self.serial

    def start(self, routine, plan_id):
        if self.active is not None:
            raise RuntimeError("Executor busy")
        self.serial += 1
        self.active = routine
        return self.serial

    def _stop_driver(self):
        try:
            if self.driver.stop() is not True:
                raise RuntimeError("DEUX stop not confirmed")
        except Exception as exc:
            self.manager.fault = str(exc) or "DEUX stop failed"
            raise

    def delivery_step(self, name):
        return self._run(Skill("delivery/" + name, {}))

    def _run(self, skill, _stopping=None):
        self._ready()
        try:
            goal = self.driver.start_skill(skill, self.manager.plan_status["plan_id"])
            if goal is None:
                raise RuntimeError("Missing goal handle")
            while True:
                yield
                self._ready()
                if self.driver.finished(goal) is True:
                    if self.driver.handoff:
                        raise Handoff()
                    return self.driver.result
        except (Exception, GeneratorExit) as cause:
            try:
                self._stop_driver()
            except Exception as exc:
                if isinstance(cause, GeneratorExit):
                    raise
                # Stopping is asynchronous, so this is the usual path: keep why the skill was stopped.
                self.manager.fault = f"{exc} after: {cause}"
                raise RuntimeError(self.manager.fault) from cause
            raise
        finally:
            if self.driver.durations:
                with self.manager.db:
                    for kind, duration in self.driver.durations:
                        self.manager.event(self.manager.plan_status, kind, duration_ms=duration)
                self.driver.durations.clear()

    def stop(self, reason):
        routine, self.active = self.active, None
        if routine is not None:
            routine.close()
        if routine is None or self.manager.plan_status.get("state") == "pending":
            self._stop_driver()

    def reset_after_inspection(self):
        """Start a fresh episode after a verified scene reset or operator recovery. Never replay motion."""
        if self.active is not None:
            raise RuntimeError("Stop the active plan before recovery")
        self._ready()
        self._stop_driver()
        if self.manager.db is not None:
            self.manager.db.close()
        self.manager = BehaviorManager(self, self.run_dir, reset=True)

    @property
    def defer_stop(self):
        return self.driver.goal_pending

    def tick(self):
        """Advance once on the same thread that calls sync_skill_list and heartbeat."""
        if self.active is None:
            return
        if self.manager.fault:
            self.stop("journal fault")
            return
        expired = self.defer_stop and time.monotonic() >= getattr(self.manager, "skill_deadline", float("inf"))
        pending = self.manager.pending_plan
        if (pending and pending[0]["list_revision"] is not None) or expired:
            from plan_executor import complete_cancel
            try:
                if not self.driver.stop():
                    return
                if self.manager.pending_plan:
                    complete_cancel(self.manager)
                    return
            except Exception as exc:
                self.manager.fault = str(exc) or "Cancellation failed"
                self.stop("unconfirmed cancellation")
                raise
        try:
            next(self.active)
        except StopIteration:
            self.active = None
        except Exception:
            self.active = None
            raise

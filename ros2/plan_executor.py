"""Single-writer plan lifecycle in the independent manager."""
import json
import math
import sqlite3
import time
from uuid import uuid4

from skill_runtime import Handoff, execute_step


TRANSITIONS = {
    "pending": {"running", "superseded", "interrupted", "failed", "succeeded"},
    "running": {"preempting", "preempted", "interrupted", "failed", "succeeded"},
    "preempting": {"preempted", "failed", "interrupted"},
}


def transition(plan, state):
    if state not in TRANSITIONS.get(plan["state"], ()):
        raise RuntimeError(f"Invalid plan transition: {plan['state']} -> {state}")
    plan["state"] = state


def finish(controller, active, state, error=""):
    # Publish terminal states only after both snapshots have committed.
    final = dict(active, error=error)
    transition(final, state)
    related = None
    if controller.pending_plan:
        pending, _ = controller.pending_plan
        final["replacement_error"] = "Replacement did not start."
        related = dict(pending, error=final["replacement_error"])
        transition(related, "interrupted")
    controller.save(final, related=related)
    active.update(final)
    if related:
        pending.update(related)
        controller.pending_plan = None


def status(controller):
    execution = controller.execution
    state = getattr(controller, "plan_status", {})
    if state.get("state") in ("running", "preempting", "pending") and not execution.owns(state["serial"]):
        finish(controller, state, "interrupted", "Execution stopped the plan.")
    return state


def submit_gui_steps(controller, plan_id, steps):
    return _submit(controller, plan_id, steps, "", None, 0, None, gui=True)


def submit(controller, plan_id, steps, replaces_plan_id="", received_at=None):
    return _submit(controller, plan_id, list(steps), replaces_plan_id, None, 0, received_at)


def sync_skill_list(controller, episode_id, robot_id, plan_id, list_revision, mode, steps,
                    skill_timeout_sec=0, deadline=None, received_at=None):
    if episode_id != controller.episode or robot_id != "deux":
        return False, "Wrong episode or robot."
    if type(list_revision) is not int or list_revision < 0 or not plan_id.strip():
        return False, "Invalid revision or plan ID."
    if mode not in ("clear_and_stop", "execute_list") or bool(steps) != (mode == "execute_list"):
        return False, "Expected execute_list with steps or clear_and_stop without steps."
    if not math.isfinite(skill_timeout_sec) or skill_timeout_sec < 0:
        return False, "Invalid skill timeout."
    if mode == "execute_list" and deadline is not None and time.monotonic() > deadline:
        return False, "Command expired."
    return _submit(controller, plan_id, list(steps), "", list_revision, skill_timeout_sec, received_at)


def _submit(controller, plan_id, steps, replaces, revision, timeout, received_at, *, gui=False):
    received_at = received_at or time.time()
    execution = controller.execution
    stopping = not steps and revision is not None
    if not plan_id.strip() or (not steps and not stopping):
        return False, "Provide a plan_id and at least one step."
    identity = json.dumps([steps, replaces, revision, float(timeout)])
    if revision is not None and revision < controller.revision:
        return False, "Stale revision."
    if controller.fault and not stopping:
        return False, controller.fault
    try:
        current = status(controller)
        row = controller.lookup(controller.episode, plan_id)
        if row:
            if row[0] != identity:
                return False, "Plan ID already used for another request."
            prior = json.loads(row[1])
            return True, f"Already accepted. {prior['state']} {prior['error']}".strip()
    except sqlite3.Error as exc:
        controller.fault = str(exc) or type(exc).__name__
        if not stopping:
            return False, controller.fault
        current = getattr(controller, "plan_status", {})
    if revision is not None and revision == controller.revision:
        return False, "Revision conflict."
    if not stopping:
        try:
            skills = execution.prepare(steps, revision=revision, gui=gui)
        except (ValueError, TypeError, KeyError, OverflowError, IndexError, AttributeError) as exc:
            return False, f"Invalid skill: {exc}"
    if replaces:
        if (current.get("state") != "running" or current.get("plan_id") != replaces
                or current["list_revision"] is not None):
            return False, "Replacement requires the current running legacy plan ID."
    elif execution.count() and not stopping:
        if (revision is None or execution.count() != 1
                or current.get("state") not in ("running", "pending", "preempting")):
            return False, "Executor busy."

    plan = dict(plan_id=plan_id, received_at=received_at, episode_id=controller.episode, execution_id=uuid4().hex,
                list_revision=revision, state="pending", step_index=0, step=skills[0][0] if steps else "",
                total=len(steps), completed=0, error="", skill_timeout_sec=timeout)
    if revision is not None and execution.count() and getattr(execution, "defer_stop", False):
        # Commit the replacement before asking the controller to cancel the old goal.
        pending = controller.pending_plan
        if pending:
            prior = pending[0].copy()
            if not prior["total"] and not stopping:
                return False, "Stop in progress."
            transition(prior, "superseded")
        else:
            prior = current.copy()
            transition(prior, "preempting")
        prior["replacement_id"] = plan_id
        try:
            controller.save(plan, identity, related=prior)
        except sqlite3.Error as exc:
            return False, str(exc)
        if not pending:
            current.update(prior)
        controller.pending_plan = (plan, [] if stopping else skills)
        controller.revision = revision
        return True, "Accepted. Awaiting goal termination."

    if stopping:
        try:
            execution.stop("clear_and_stop")
            status(controller)
            transition(plan, "succeeded")
            controller.save(plan, identity, event="stop_applied")
            controller.revision = revision
        except Exception as exc:
            controller.fault = str(exc) or type(exc).__name__
            return False, f"Stop or journal failure: {exc}"
        return True, "Stopped."

    if current.get("state") == "failed" and current.get("list_revision") is not None:
        if revision is None:
            return False, "Recovery requires a new revision or scene reset."
        try:
            plan["initial_hand_contacts"] = execution.contacts(recovery=True)
        except Exception as exc:
            controller.fault = str(exc) or type(exc).__name__
            return False, controller.fault

    if replaces:
        prior = current.copy()
        transition(prior, "preempting")
        prior["replacement_id"] = plan_id
    try:
        controller.save(plan, identity, related=prior if replaces else None)
    except sqlite3.Error as exc:
        return False, str(exc)
    if revision is not None:
        controller.revision = revision
    if replaces:
        controller.pending_plan = (plan, skills)
        current.update(prior)
        return True, "Replacement accepted; awaiting safe handoff."
    return register(controller, current, plan, skills)


def register(controller, current, plan, skills):
    execution = controller.execution
    revision = plan["list_revision"]
    plan_id = plan["plan_id"]
    try:
        if execution.count():
            current["cancel_state"] = "superseded" if current["state"] == "pending" else "preempted"
            execution.stop("revision replaced")
            if "cancel_state" in current:
                finish(controller, current, current.pop("cancel_state"))
            plan["previous"] = previous(current)
        controller.pending_plan = None
        if revision is None:
            transition(plan, "running")
        plan["serial"] = execution.start(run(controller, plan, skills), plan_id)
        controller.plan_status = plan
        controller.save(plan, event="plan_registered" if revision is not None else "plan_running")
    except Exception as exc:
        controller.fault = str(exc) or type(exc).__name__
        if getattr(controller, "plan_status", None) is plan:
            execution.stop("registration failed")
        if plan["state"] in TRANSITIONS:
            finish(controller, plan, "failed", str(exc))
        return False, str(exc)
    return True, "Accepted."


def complete_cancel(controller):
    """Apply the pending revision once the driver confirms no previous goal remains."""
    plan, skills = controller.pending_plan
    controller.pending_plan = None
    if skills:
        return register(controller, controller.plan_status, plan, skills)
    controller.execution.stop("clear_and_stop")
    stopped = dict(plan)
    transition(stopped, "succeeded")
    controller.save(stopped, event="stop_applied")


def previous(plan):
    return {key: plan[key] for key in ("plan_id", "state", "completed", "step_index", "step")}


def run(controller, active, actions):
    try:
        while True:
            if active["state"] == "pending":
                transition(active, "running")
                controller.save(active)
            for index, (name, start) in enumerate(actions):
                if controller.pending_plan:
                    break
                active.update(step_index=index, step=name, skill_started_at=time.time())
                controller.save(active, event="skill_started")
                try:
                    result = yield from execute_step(controller, active, start)
                    if result is not None:
                        active.setdefault("step_results", {})[str(index)] = result
                except Handoff:
                    if not controller.pending_plan:
                        raise
                    break
                active.pop("skill_started_at")
                active["completed"] += 1
                controller.save(active, event="skill_succeeded")
            if not controller.pending_plan:
                finish(controller, active, "succeeded")
                return
            contacts = controller.execution.contacts(recovery=False)
            transition(active, "preempted")
            completed_plan = active
            prior = previous(active)
            prior["hand_contacts"] = contacts
            serial = active["serial"]
            active, actions = controller.pending_plan
            controller.pending_plan = None
            transition(active, "running")
            active.update(previous=prior, serial=serial)
            controller.plan_status = active
            controller.save(completed_plan, related=active)
            yield
    except GeneratorExit:
        state = active.pop("cancel_state", "interrupted")
        finish(controller, active, state, "Execution stopped the plan." if state == "interrupted" else "")
        raise
    except Exception as exc:
        if active["state"] in TRANSITIONS:
            finish(controller, active, "failed", str(exc))
        raise

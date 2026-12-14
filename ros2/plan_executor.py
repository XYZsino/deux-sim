"""Run plans on the simulation thread shared with GUI routines."""
import json
import math
import sqlite3
import time
from uuid import uuid4

from behavior_manager import manager
from skill_runtime import bind, execute
from tool_catalog import TOOLS


TRANSITIONS = {
    "pending": {"running", "superseded", "interrupted", "failed", "succeeded"},
    "running": {"preempting", "preempted", "interrupted", "failed", "succeeded"},
    "preempting": {"preempted", "failed", "interrupted"},
}


def transition(plan, state):
    if state not in TRANSITIONS.get(plan["state"], ()):
        raise RuntimeError(f"Invalid plan transition: {plan['state']} -> {state}")
    plan["state"] = state


def finish(live, active, state, error=""):
    transition(active, state)
    active["error"] = error
    if live.pending_plan:
        pending, _ = live.pending_plan
        live.pending_plan = None
        active["replacement_error"] = "Replacement did not start."
        transition(pending, "interrupted")
        pending["error"] = active["replacement_error"]
        manager(live).save(active, related=pending)
    else:
        manager(live).save(active)


def status(live):
    manager(live)
    state = getattr(live, "plan_status", {})
    if state.get("state") in ("running", "preempting", "pending") and not any(
        live.script_meta.get(id(gen), {}).get("serial") == state["serial"] for gen in live.script
    ):
        finish(live, state, "interrupted", "Simulation stopped the plan.")
    return state


def submit_gui(live, name, build_plan=None):
    if live.script:
        return {"ok": False, "error": "Executor busy."}
    actions = build_plan(live.sim, live.session) if build_plan else None
    plan_id = (f"gui-{name}-" if actions else "gui-") + uuid4().hex
    steps = list(actions) if actions is not None else [name]
    ok, error = _submit(live, plan_id, steps, "", None, 0, None, gui=True, actions=actions)
    if not ok:
        return {"ok": False, "error": error}
    return {"ok": True, "playing": name, "serial": live.plan_status["serial"], "plan_id": plan_id}


def submit(live, plan_id, steps, replaces_plan_id="", received_at=None):
    return _submit(live, plan_id, list(steps), replaces_plan_id, None, 0, received_at)


def sync_skill_list(live, episode_id, robot_id, plan_id, list_revision, mode, steps,
                    skill_timeout_sec=0, deadline=None, received_at=None):
    controller = manager(live)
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
    return _submit(live, plan_id, list(steps), "", list_revision, skill_timeout_sec, received_at)


def stop(live, reason):
    # Cancel both queued and running generators before accepting another owner.
    serials = [live.script_meta[id(gen)]["serial"] for gen in live.script]
    try:
        live.stop_scripts(reason)
    finally:
        live.control_cutoff = time.monotonic()
        if hasattr(live, "clear_ros_control"):
            live.clear_ros_control()
    for serial in serials:
        error = getattr(live, "ended", {}).get(serial, {}).get("error")
        if error:
            raise RuntimeError(error)


def _submit(live, plan_id, steps, replaces, revision, timeout, received_at, *, gui=False, actions=None):
    received_at = received_at or time.time()
    controller = manager(live)
    stopping = not steps and revision is not None
    if not plan_id.strip() or (not steps and not stopping):
        return False, "Provide a plan_id and at least one step."
    identity = json.dumps([steps, replaces, revision, float(timeout)])
    if revision is not None and revision < controller.revision:
        return False, "Stale revision."
    try:
        current = status(live)
        row = controller.lookup(controller.episode, plan_id)
        if row:
            if row[0] != identity:
                return False, "Plan ID already used for another request."
            prior = json.loads(row[1])
            return True, f"Already accepted. {prior['state']} {prior['error']}".strip()
    except sqlite3.Error as exc:
        controller.fault = str(exc)
        if not stopping:
            return False, controller.fault
        current = getattr(live, "plan_status", {})
    if revision is not None and revision == controller.revision:
        return False, "Revision conflict."
    if controller.fault and not stopping:
        return False, controller.fault
    if not stopping:
        # A later handoff may still need the scene's ordinary tools.
        routines = live.routines()
        if actions:
            routines = {**routines, **actions}
        try:
            skills = [bind(step, routines, gui=gui) for step in steps]
        except (ValueError, TypeError, KeyError, OverflowError, IndexError, AttributeError) as exc:
            return False, f"Invalid skill: {exc}"
    if replaces:
        if (current.get("state") != "running" or current.get("plan_id") != replaces
                or current["list_revision"] is not None):
            return False, "Replacement requires the current running legacy plan ID."
    elif live.script and not stopping:
        if (revision is None or len(live.script) != 1
                or current.get("state") not in ("running", "pending", "preempting")):
            return False, "Executor busy."

    plan = dict(plan_id=plan_id, received_at=received_at, episode_id=controller.episode, execution_id=uuid4().hex,
                list_revision=revision, state="pending", step_index=0, step=skills[0].name if steps else "",
                total=len(steps), completed=0, error="", skill_timeout_sec=timeout)
    if stopping:
        controller.revision = revision
        try:
            stop(live, "clear_and_stop")
            status(live)
            transition(plan, "succeeded")
            controller.save(plan, identity, event="stop_applied")
        except Exception as exc:
            controller.fault = str(exc)
            return False, f"Stop or journal failure: {exc}"
        return True, "Stopped."

    if current.get("state") == "failed" and current.get("list_revision") is not None:
        if revision is None:
            return False, "Recovery requires a new revision or scene reset."
        try:
            if not live.sim.state_is_finite():
                raise RuntimeError("Invalid simulation state. Reset required.")
            plan["initial_hand_contacts"] = live.ns["hand_contacts"](live.sim)
        except Exception as exc:
            controller.fault = str(exc)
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
        live.pending_plan = (plan, skills)
        current.update(prior)
        return True, "Replacement accepted; awaiting safe handoff."
    try:
        if live.script:
            current["cancel_state"] = "superseded" if current["state"] == "pending" else "preempted"
            stop(live, "revision replaced")
            if "cancel_state" in current:
                finish(live, current, current.pop("cancel_state"))
            plan["previous"] = previous(current)
        live.pending_plan = None
        if revision is None:
            transition(plan, "running")
        plan["serial"] = live.start_script(run(live, plan, skills, routines),
                                           name=f"Plan: {plan_id}", drives_page=True)
        live.plan_status = plan
        controller.save(plan, event="plan_registered" if revision is not None else "plan_running")
    except Exception as exc:
        controller.fault = str(exc)
        if getattr(live, "plan_status", None) is plan:
            stop(live, "registration failed")
        if plan["state"] in TRANSITIONS:
            finish(live, plan, "failed", str(exc))
        return False, str(exc)
    return True, "Accepted."


def previous(plan):
    return {key: plan[key] for key in ("plan_id", "state", "completed", "step_index", "step")}


def run(live, active, actions, routines):
    from handoff import ToolStopped
    controller = manager(live)
    try:
        while True:
            if active["state"] == "pending":
                transition(active, "running")
                controller.save(active)
            for index, skill in enumerate(actions):
                if live.pending_plan:
                    break
                active.update(step_index=index, step=skill.name, skill_started_at=time.time())
                controller.save(active, event="skill_started")
                try:
                    routine = skill.run(live, routines, lambda: live.pending_plan is not None)
                    result = yield from execute(routine, active["skill_timeout_sec"])
                    if result is not None:
                        active.setdefault("step_results", {})[str(index)] = result
                except ToolStopped:
                    if not live.pending_plan:
                        raise
                    break
                active.pop("skill_started_at")
                active["completed"] += 1
                controller.save(active, event="skill_succeeded")
            if not live.pending_plan:
                finish(live, active, "succeeded")
                return
            contacts = live.ns["hand_contacts"](live.sim)
            transition(active, "preempted")
            completed_plan = active
            prior = previous(active)
            prior["hand_contacts"] = contacts
            serial = active["serial"]
            active, actions = live.pending_plan
            live.pending_plan = None
            transition(active, "running")
            active.update(previous=prior, serial=serial)
            live.plan_status = active
            live.script_meta[id(live.script[0])]["name"] = f"Plan: {active['plan_id']}"
            controller.save(completed_plan, related=active)
            yield
    except GeneratorExit:
        state = active.pop("cancel_state", "interrupted")
        finish(live, active, state, "Simulation stopped the plan." if state == "interrupted" else "")
        raise
    except Exception as exc:
        if active["state"] in TRANSITIONS:
            finish(live, active, "failed", str(exc))
        raise

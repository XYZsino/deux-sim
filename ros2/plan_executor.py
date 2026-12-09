"""Run an ordered plan on the same simulation thread as the GUI routines."""

TOOLS = {
    f"{prefix}{action}/{side}/{kind}": ("Align: " if prefix else "") + phrase
    for side in ("left", "right")
    for kind, word in (("cola", "coke"), ("gopizza", "pizza"))
    for action, phrase in (("pick", f"Pick up the {word} with your {side} hand."),
                           ("place", f"Place the {word} on the tray with your {side} hand."))
    for prefix in ("", "align_")
}


def status(live):
    state = getattr(live, "plan_status", {})
    if state.get("state") in ("running", "preempting") and not any(
        live.script_meta.get(id(gen), {}).get("serial") == state["serial"] for gen in live.script
    ):
        state.update(state="interrupted", error="Simulation stopped the plan.")
        if getattr(live, "pending_plan", None):
            state["replacement_error"] = "Replacement did not start."
            live.pending_plan = None
    return state


def submit(live, plan_id, steps, replaces_plan_id=""):
    current = status(live)
    if not plan_id.strip() or not steps:
        return False, "Provide a plan_id and at least one step."
    if not hasattr(live, "submitted_plans"):
        live.submitted_plans = {}
    identity = (list(steps), replaces_plan_id)
    if plan_id in live.submitted_plans:
        if identity != live.submitted_plans[plan_id]:
            return False, "This plan_id already identifies another request."
        return True, "Already accepted."
    routines = live.routines()
    for step in steps:
        if TOOLS.get(step) not in routines:
            return False, f"Unavailable tool: {step}"
    state = dict(plan_id=plan_id, state="running", step_index=0, step=steps[0],
                 total=len(steps), completed=0, error="")
    if replaces_plan_id:
        if current.get("state") != "running" or current.get("plan_id") != replaces_plan_id:
            return False, "Replacement requires the current running plan ID."
        live.pending_plan = (state, list(steps))
        current.update(state="preempting", replacement_id=plan_id)
        live.submitted_plans[plan_id] = identity
        return True, "Replacement accepted; awaiting safe handoff."
    if live.script:
        return False, "Executor busy."

    def run(active, actions):
        from handoff import ToolStopped
        try:
            while True:
                for index, step in enumerate(actions):
                    if live.pending_plan:
                        break
                    active.update(step_index=index, step=step)
                    try:
                        yield from routines[TOOLS[step]](
                            live.sim, live.session, stopping=lambda: live.pending_plan is not None)
                    except ToolStopped:
                        if not live.pending_plan:
                            raise
                        break
                    active["completed"] += 1
                if not live.pending_plan:
                    active["state"] = "succeeded"
                    return
                active["state"] = "preempted"
                prior = {key: active[key] for key in
                         ("plan_id", "state", "completed", "step_index", "step")}
                prior["hand_contacts"] = live.ns["hand_contacts"](live.sim)
                active, actions = live.pending_plan
                live.pending_plan = None
                active.update(previous=prior, serial=state["serial"])
                live.plan_status = active
                live.script_meta[id(live.script[0])]["name"] = f"Plan: {active['plan_id']}"
                # Let subscribers observe the handoff before executing the replacement.
                yield
        except GeneratorExit:
            active.update(state="interrupted", error="Simulation stopped the plan.")
            raise
        except Exception as exc:
            active.update(state="failed", error=str(exc))
            raise
        finally:
            if live.pending_plan:
                active["replacement_error"] = "Replacement did not start."
                live.pending_plan = None

    live.pending_plan = None
    state["serial"] = live.start_script(run(state, list(steps)), name=f"Plan: {plan_id}", drives_page=True)
    live.submitted_plans[plan_id] = identity
    live.plan_status = state
    return True, "Accepted."

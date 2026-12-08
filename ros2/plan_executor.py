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
    if state.get("state") == "running" and not any(
        live.script_meta.get(id(gen), {}).get("serial") == state["serial"] for gen in live.script
    ):
        state.update(state="interrupted", error="Simulation stopped the plan.")
    return state


def submit(live, plan_id, steps):
    current = status(live)
    if not plan_id.strip() or not steps:
        return False, "Provide a plan_id and at least one step."
    if not hasattr(live, "submitted_plans"):
        live.submitted_plans = {}
    if plan_id in live.submitted_plans:
        if steps != live.submitted_plans[plan_id]:
            return False, "This plan_id already identifies different steps."
        return True, "Already accepted."
    if live.script or current.get("state") == "running":
        return False, "Executor busy."
    routines = live.routines()
    for step in steps:
        if TOOLS.get(step) not in routines:
            return False, f"Unavailable tool: {step}"

    state = dict(plan_id=plan_id, state="running", step_index=0, step=steps[0],
                 total=len(steps), completed=0, error="")

    def run():
        try:
            for index, step in enumerate(steps):
                state.update(step_index=index, step=step)
                yield from routines[TOOLS[step]](live.sim, live.session)
                state["completed"] += 1
        except GeneratorExit:
            state.update(state="interrupted", error="Simulation stopped the plan.")
            raise
        except Exception as exc:
            state.update(state="failed", error=str(exc))
            raise
        state["state"] = "succeeded"

    state["serial"] = live.start_script(run(), name=f"Plan: {plan_id}", drives_page=True)
    live.submitted_plans[plan_id] = list(steps)
    live.plan_status = state
    return True, "Accepted."

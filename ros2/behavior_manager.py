"""Single-writer execution journal. All plan mutations run on the manager executor thread."""
import json
import sqlite3
import time
from uuid import uuid4


class BehaviorManager:
    def __init__(self, execution, run_dir, *, reset=False):
        self.execution = execution
        self.pending_plan = None
        self.plan_status = {}
        self.episode = uuid4().hex
        self.revision = -1
        self.fault = ""
        self.db = None
        try:
            path = run_dir / "plans.sqlite3" if run_dir is not None else ":memory:"
            self.db = sqlite3.connect(path, timeout=0.1)
            self.db.execute("""CREATE TABLE IF NOT EXISTS plans (
                episode TEXT, plan TEXT, request TEXT, state TEXT, snapshot TEXT,
                PRIMARY KEY (episode, plan))""")
            self.db.execute("CREATE TABLE IF NOT EXISTS recovery (reason TEXT)")
            self.db.execute("""CREATE TABLE IF NOT EXISTS execution_events (
                id INTEGER PRIMARY KEY, episode TEXT NOT NULL, plan TEXT NOT NULL,
                timestamp REAL NOT NULL, event TEXT NOT NULL, data TEXT NOT NULL)""")
            self.db.execute("""CREATE INDEX IF NOT EXISTS episode_events
                             ON execution_events(episode, id)""")
            with self.db:
                rows = self.db.execute(
                    "SELECT snapshot FROM plans WHERE state IN ('pending','running','preempting')"
                ).fetchall()
                for (snapshot,) in rows:
                    plan = json.loads(snapshot)
                    plan.update(state="interrupted", error="Host restarted or scene reset.")
                    self.write(plan)
                if reset:
                    self.db.execute("DELETE FROM recovery")
                elif rows:
                    self.db.execute("INSERT INTO recovery VALUES (?)",
                                    ("Unfinished plan after restart. Inspect scene and reset.",))
                reason = self.db.execute("SELECT reason FROM recovery LIMIT 1").fetchone()
                if reason:
                    self.fault = reason[0]
        except sqlite3.Error as exc:
            self.fault = str(exc)

    def lookup(self, episode, plan_id):
        if self.db is None:
            raise sqlite3.OperationalError(self.fault)
        return self.db.execute(
            "SELECT request, snapshot FROM plans WHERE episode=? AND plan=?",
            (episode, plan_id),
        ).fetchone()

    def event(self, plan, kind, **details):
        payload = {key: plan.get(key) for key in (
            "state", "step", "step_index", "completed", "total", "list_revision",
            "execution_id", "error", "replacement_id")}
        if plan.get("total") and plan.get("execution_id"):
            parent = f"{plan['execution_id']}/{plan['step_index']}"
            payload["skill_id"] = parent
            if kind == "skill_expanded":
                payload["children"] = plan["children"][str(plan["step_index"])]
            index = plan.get("child_index")
            if kind == "skill_child_succeeded":
                index = plan["child_completed"] - 1
            if index is not None:
                payload.update(child_index=index, child_step=plan["children"][str(plan["step_index"])][index])
                if kind.startswith("skill_child_") or "duration_ms" in details:
                    payload.update(skill_id=f"{parent}/{index}", parent_skill_id=parent)
        if kind == "item_ready":
            payload.update(target=plan["target"], lookahead=plan["lookahead"], wait_s=plan["wait_s"])
        payload.update(details)
        timestamp = details.get("received_at") or time.time()
        self.db.execute("INSERT INTO execution_events(episode,plan,timestamp,event,data) VALUES(?,?,?,?,?)",
                        (plan["episode_id"], plan["plan_id"], timestamp, kind, json.dumps(payload)))

    def write(self, plan, identity=None, event=None):
        started = time.perf_counter()
        if identity is None:
            self.db.execute("UPDATE plans SET state=?, snapshot=? WHERE episode=? AND plan=?",
                            (plan["state"], json.dumps(plan), plan["episode_id"], plan["plan_id"]))
        else:
            self.db.execute("INSERT INTO plans VALUES (?,?,?,?,?)",
                            (self.episode, plan["plan_id"], identity, plan["state"], json.dumps(plan)))

        write_ms = (time.perf_counter() - started) * 1000
        if identity is not None:
            self.event(plan, "command_received", state="pending", received_at=plan.get("received_at"))
        kind = event or ("plan_" + plan["state"])
        if kind in ("plan_failed", "plan_preempted", "plan_interrupted") and plan.get("skill_started_at"):
            if "child_index" in plan:
                self.event(plan, kind.replace("plan_", "skill_child_"))
            self.event(plan, kind.replace("plan_", "skill_"))
        self.event(plan, kind, write_ms=write_ms)

    def save(self, plan, identity=None, *, related=None, event=None):
        try:
            if self.db is None:
                raise sqlite3.OperationalError(self.fault)
            with self.db:
                self.write(plan, identity, event)
                if related is not None:
                    self.write(related)
        except sqlite3.Error as exc:
            self.fault = str(exc)
            raise


def heartbeat(controller):
    from plan_executor import status
    # After a write fault don't attempt another transition from the heartbeat.
    try:
        plan = status(controller) if not controller.fault else {}
    except sqlite3.Error:
        plan = {}
    state = plan.get("state")
    if controller.fault:
        state = "faulted"
    elif state == "failed" and plan.get("list_revision") is not None:
        state = "recovering"
    elif state not in ("running", "preempting", "pending"):
        state = "idle"
    return dict(episode_id=controller.episode, robot_id="deux", list_revision=controller.revision, runtime={},
                manager_state=state, fault=controller.fault, plan=plan, timestamp=time.time())


def result(controller, episode, plan_id):
    from plan_executor import status
    if not controller.fault:
        status(controller)
    row = controller.lookup(episode, plan_id)
    return json.loads(row[1]) if row else None

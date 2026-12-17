"""Single-writer behavior process. The simulator and its control socket are not mounted."""
import argparse
import fcntl
from functools import partial
import json
import math
from pathlib import Path
import time
from uuid import uuid4

import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory as Follow
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.task import Future
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosidl_runtime_py.convert import message_to_ordereddict
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectoryPoint
from unique_identifier_msgs.msg import UUID

from arm_action import ARM_ACTION, JOINTS, SIM_ACTION
from deux_sim_msgs.action import RunSimSkill
from skill_runtime import bind
from tool_catalog import TOOLS
from behavior_manager import heartbeat, result
from deux_execution import DeuxExecution
from deux_sim_msgs.srv import GetPlan, Grasp, SubmitPlan, SyncSkillList
from plan_executor import submit, submit_gui_steps, sync_skill_list

DURABLE = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def arm_action(skill):
    return skill.name == "execute_trajectory" or (
        skill.name == "move_joints" and "lift_joint" not in skill.args["joint_names"])


class RosSkills:
    def __init__(self, node):
        self.client = ActionClient(node, Follow, ARM_ACTION)
        self.sim = ActionClient(node, RunSimSkill, SIM_ACTION)
        self.mode = {}
        self.tool = {}
        self.positions = {}
        self.joints_at = self.tool_at = -math.inf
        self.request = None
        node.create_subscription(String, "/state/status", self.on_mode, DURABLE)
        node.create_subscription(String, "/deux_sim/tool_status", self.on_tool, 1)
        node.create_subscription(JointState, "/arm/joint_states", self.on_joints, 1)

    def on_mode(self, msg):
        self.mode = parse(msg.data)

    def on_tool(self, msg):
        self.tool = parse(msg.data)
        self.tool_at = time.monotonic()

    def on_joints(self, msg):
        self.positions = dict(zip(msg.name, msg.position))
        if (len(msg.name) == len(msg.position) == len(JOINTS) and self.positions.keys() == JOINTS
                and all(map(math.isfinite, msg.position))):
            self.joints_at = time.monotonic()
        else:
            self.joints_at = -math.inf

    @property
    def goal_pending(self):
        return self.request is not None

    def status(self):
        running = self.tool.get("running", {})
        return dict(mode=self.mode.get("mode"), teleop=self.mode.get("teleop"),
                    feedback_fresh=time.monotonic() - min(self.joints_at, self.tool_at) < 1,
                    control_owned=bool(self.tool.get("session")) and self.client.server_is_ready()
                    and isinstance(running, dict) and (not running or self.goal_pending
                    and (running.get("name") in ("FollowJointTrajectory", "RunSimSkill")
                         or running.get("name") in GRASPS)),
                    hand_contacts=self.tool.get("hand_contacts"))

    def bind(self, step, *, gui, revision):
        routines = self.tool.get("gui", {}).get("steps", []) if gui else TOOLS
        skill = bind(step, [step], gui=True) if step in ("deliver_order", "deliver_mochi") else bind(step, routines, gui=gui)
        if not arm_action(skill) and not self.sim.server_is_ready():
            raise ValueError("Simulator skill server not ready")
        return skill

    def start_skill(self, skill, plan_id):
        self.result = None
        self.handoff = False
        self.durations = []
        self.runtime = {}
        self.kind = skill.name
        if arm_action(skill) and skill.name == "move_joints":
            return self.start(skill.args["joint_names"], skill.args["positions"], skill.args["seconds"])
        if skill.name == "execute_trajectory":
            return self.trajectory(skill.args["trajectory"])
        step = json.dumps(dict(skill=skill.name, **skill.args)) if skill.args else skill.name
        goal = RunSimSkill.Goal(step=step, plan_id=plan_id)
        return self.dispatch(self.sim, goal, math.inf)

    def start(self, joint_names, positions, seconds):
        sec, ns = divmod(round(seconds * 1e9), 10**9)
        return self.send(joint_names, [JointTrajectoryPoint(positions=positions,
                         time_from_start=Duration(sec=sec, nanosec=ns))], seconds)

    def trajectory(self, trajectory):
        names = trajectory["joint_names"]
        points = [JointTrajectoryPoint(positions=p["positions"], time_from_start=Duration(**p["time_from_start"]))
                  for p in trajectory["points"]]
        if any(abs(self.positions[n] - q) > .05 for n, q in zip(names, points[0].positions)):
            raise ValueError("Stale trajectory start")
        end = points[-1].time_from_start
        return self.send(names, points, end.sec + end.nanosec / 1e9)

    def send(self, names, points, seconds):
        goal = Follow.Goal()
        goal.trajectory.joint_names = names
        goal.trajectory.points = points
        return self.dispatch(self.client, goal, seconds + 10)

    def dispatch(self, client, goal, timeout):
        if self.goal_pending:
            raise RuntimeError("Previous goal not terminated")
        self.token = uuid4()
        self.started = time.monotonic()
        self.deadline = self.started + timeout
        self.cancel_deadline = None
        self.handle = self.outcome = None
        self.request = client.send_goal_async(goal, goal_uuid=UUID(uuid=list(self.token.bytes)),
                                              feedback_callback=self.feedback if client is self.sim else None)
        return self.token

    def feedback(self, msg):
        if self.goal_pending and bytes(msg.goal_id.uuid) == self.token.bytes:
            data = parse(msg.feedback.runtime_json)
            self.runtime = {"operation": data["operation"]} if "operation" in data else {}

    def poll(self, cancelling):
        if self.handle is None and self.request.done():
            self.handle = self.request.result()
            if not self.handle.accepted:
                self.request = None
                if cancelling:
                    return True
                raise RuntimeError("Skill goal rejected")
            self.outcome = self.handle.get_result_async()
        if self.outcome is not None and self.outcome.done():
            reply = self.outcome.result()
            if reply.status not in (GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_ABORTED):
                raise RuntimeError("Unconfirmed skill goal outcome")
            self.request = None
            if isinstance(reply.result, RunSimSkill.Result):
                for kind, duration in json.loads(reply.result.durations_json or "[]"):
                    if (kind not in ("policy_request", "motion_planning") or type(duration) not in (int, float)
                            or not math.isfinite(duration) or duration < 0):
                        raise ValueError("Invalid skill duration")
                    self.durations.append((kind, duration))
            if cancelling and reply.status == GoalStatus.STATUS_CANCELED:
                return True
            if reply.status != GoalStatus.STATUS_SUCCEEDED or reply.result.error_code != 0:
                raise RuntimeError(reply.result.error_string or "Skill goal failed")
            if not cancelling and isinstance(reply.result, RunSimSkill.Result):
                self.result = json.loads(reply.result.result_json)
                self.handoff = reply.result.handoff
            return True
        return False

    def finished(self, goal):
        if goal != self.token:
            raise RuntimeError("Stale goal")
        if time.monotonic() >= self.deadline:
            raise TimeoutError("Skill action timeout")
        return self.poll(False)

    def stop(self):
        if not self.goal_pending:
            return True
        # Drain late replies without granting the pending plan permission to start.
        done = self.poll(True)
        if self.cancel_deadline is not None and time.monotonic() >= self.cancel_deadline:
            raise TimeoutError("Goal termination not confirmed")
        if done:
            return True
        if self.cancel_deadline is None:
            self.cancel_deadline = time.monotonic() + 3
            self.cancel_sent = False
        if self.handle is not None and not self.cancel_sent:
            self.handle.cancel_goal_async()
            self.cancel_sent = True
        return False


def parse(data):
    try:
        data = json.loads(data)
        return data if isinstance(data, dict) else {}
    except ValueError:
        return {}


GRASPS = {path for path, tool in TOOLS.items() if tool.action == "grasp"}


class ManagerNode(Node):
    def __init__(self, directory, recover):
        super().__init__("deux_behavior_manager")
        self.skills = RosSkills(self)
        self.robot = DeuxExecution(self.skills, directory)
        self.session = None
        self.previous_plan = None
        self.last_gui = None
        self.recover = recover and bool(self.robot.manager.fault)
        self.behavior = self.create_publisher(String, "/deux_sim/behavior_status", DURABLE)
        self.plans = self.create_publisher(String, "/deux_sim/plan_status", DURABLE)
        self.create_service(SubmitPlan, "/deux_sim/submit_plan", self.sync)
        self.create_service(SyncSkillList, "/deux_sim/sync_skill_list", self.sync)
        self.create_service(GetPlan, "/deux_sim/get_plan", self.lookup)
        self.grasp = None
        self.create_service(Grasp, "/deux_sim/grasp", self.grasp_request, callback_group=ReentrantCallbackGroup())
        for path in GRASPS:
            self.create_service(Trigger, "/deux_sim/" + path, partial(self.start_grasp, path))
        self.create_timer(.02, self.tick)
        self.create_timer(.1, self.publish)

    async def grasp_request(self, req, res):
        path = f"grasp/{req.side}/{req.object}"
        if path not in GRASPS:
            res.message = "Expected side left/right and object cola/gopizza/breadbag/mochi_blueberry."
            return res
        self.start_grasp(path, req, res)
        if res.success:
            res.success, res.message = await self.grasp[1]
        return res

    def start_grasp(self, path, req, res):
        manager = self.robot.manager
        if not self.session:
            res.message = "Simulator unavailable."
            return res
        if self.grasp and not self.grasp[1].done():
            res.message = "Grasp already running."
            return res
        plan_id = "grasp-" + uuid4().hex
        res.success, res.message = submit(manager, plan_id, [path])
        if res.success:
            # Negative serials distinguish a managed grasp from simulator script IDs.
            serial = -int(plan_id[-12:], 16) - 1
            self.grasp = manager.plan_status, Future(), dict(name=path, serial=serial, how="")
            res.message = json.dumps(dict(ok=True, playing=path, serial=serial, pid=self.session[0],
                                          episode_id=manager.episode, plan_id=plan_id))
        return res

    def sync(self, req, res):
        try:
            accept = submit if isinstance(req, SubmitPlan.Request) else sync_skill_list
            res.accepted, res.message = accept(self.robot.manager, **message_to_ordereddict(req))
        except Exception as exc:
            self.robot.manager.fault = res.message = str(exc) or type(exc).__name__
        self.publish()
        return res

    def lookup(self, req, res):
        try:
            plan = result(self.robot.manager, req.episode_id, req.plan_id)
            res.found = plan is not None
            res.status_json = json.dumps(plan)
        except Exception as exc:
            res.status_json = json.dumps(dict(error=str(exc)))
        return res

    def tick(self):
        session = self.skills.tool.get("session")
        try:
            if session and session != self.session:
                if self.session is not None:
                    # Restocking advances the scene generation. Reset advances the reset counter.
                    manager = self.robot.manager
                    self.recover = (session[0] == self.session[0] and session[1:] > self.session[1:]
                                    and not manager.fault and not self.robot.active and not manager.pending_plan
                                    and not self.skills.goal_pending and not self.skills.tool.get("running")
                                    and manager.plan_status.get("state") in (None, "succeeded", "interrupted", "preempted", "failed"))
                    if not manager.fault:
                        manager.fault = "Simulator session changed. Inspect and recover."
                self.session = session
            if self.recover and self.robot.manager.fault and not self.skills.tool.get("running"):
                state = self.skills.status()
                if state["control_owned"] and state["feedback_fresh"] and state["mode"] == "standby" and state["teleop"] == "off":
                    self.robot.reset_after_inspection()
                    self.recover = False
            if self.robot.manager.fault and not self.robot.active and self.skills.goal_pending:
                self.skills.stop()
            gui = self.skills.tool.get("gui")
            if gui and gui["plan_id"] != self.last_gui:
                self.last_gui = gui["plan_id"]
                manager = self.robot.manager
                if (not self.robot.active and gui["episode"] == manager.episode
                        and gui["revision"] == manager.revision and gui["session"] == session
                        and 0 <= time.monotonic() - gui["sent"] < 2):
                    submit_gui_steps(manager, self.last_gui, gui["steps"])
                    self.publish()
            self.robot.tick()
        except Exception as exc:
            self.get_logger().error(str(exc), throttle_duration_sec=2)

    def publish(self):
        sample = heartbeat(self.robot.manager)
        if self.grasp:
            plan, future, tool = self.grasp
            if not future.done() and (plan["state"] not in ("running", "preempting") or sample["fault"]):
                success = plan["state"] == "succeeded"
                error = plan["error"] or sample["fault"]
                tool.update(how="finished" if success else plan["state"], error=error,
                            last_serial=(self.skills.tool.get("last") or {}).get("serial"))
                future.set_result((success, error or tool["how"]))
            if plan["episode_id"] == sample["episode_id"] and sample["plan"].get("plan_id") == plan["plan_id"]:
                sample["grasp"] = tool
            elif future.done():
                self.grasp = None
        runtime = sample["runtime"]
        runtime.update(session=self.session, feedback_fresh=self.skills.status()["feedback_fresh"])
        planner = self.skills.tool.get("planner", {})
        runtime.update({k: planner[k] for k in ("planner_state", "planner_error", "phase_age_sec") if k in planner})
        if self.skills.goal_pending:
            runtime.update(self.skills.runtime)
            pending = self.robot.manager.pending_plan
            if pending and pending[0]["list_revision"] is None:
                runtime["handoff"] = True
            runtime.update(request_id=self.skills.token.hex, kind=self.skills.kind,
                           elapsed_sec=time.monotonic() - self.skills.started)
        self.behavior.publish(String(data=json.dumps(sample)))
        snapshot = json.dumps(sample["plan"])
        if self.previous_plan != snapshot:
            self.plans.publish(String(data=snapshot))
            self.previous_plan = snapshot


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--recover", action="store_true")
    args = parser.parse_args()
    directory = Path("/journal")
    with (directory / "manager.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        rclpy.init()
        node = ManagerNode(directory, args.recover)
        try:
            rclpy.spin(node)
        finally:
            if node.robot.manager.db is not None:
                node.robot.manager.db.close()
            node.destroy_node()
            rclpy.try_shutdown()

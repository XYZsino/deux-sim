"""One action slot shared by standard arm trajectories and simulator skills."""
import json
import math
import time

from control_msgs.action import FollowJointTrajectory as Follow
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.task import Future
from std_msgs.msg import String

from skill_runtime import arm_names
from deux_sim_msgs.action import RunSimSkill

SIM_ACTION = "/deux_sim/run_skill"

ARM_ACTION = "/arm/deux_arm_controller/follow_joint_trajectory"
JOINTS = set(arm_names("left") + arm_names("right"))


def seconds(duration):
    return duration.sec + duration.nanosec / 1e9


def positions(trajectory):
    return [list(trajectory.joint_names), [seconds(p.time_from_start) for p in trajectory.points],
            [list(p.positions) for p in trajectory.points]]


def valid(goal):
    t = goal.trajectory
    names = t.joint_names
    if (not names or not t.points or len(set(names)) != len(names) or not JOINTS.issuperset(names)
            or seconds(t.header.stamp) or goal.multi_dof_trajectory.points or goal.multi_dof_trajectory.joint_names
            or goal.path_tolerance or goal.component_path_tolerance or goal.component_goal_tolerance
            or seconds(goal.goal_time_tolerance) < 0):
        return False
    previous = -1
    for p in t.points:
        current = seconds(p.time_from_start)
        if (current < 0 or current <= previous or p.velocities or p.accelerations or p.effort
                or len(p.positions) != len(names) or not all(map(math.isfinite, p.positions))):
            return False
        previous = current
    return (len({v.name for v in goal.goal_tolerance}) == len(goal.goal_tolerance)
            and all(v.name in names and math.isfinite(v.position) and v.position >= 0
                    and not v.velocity and not v.acceleration for v in goal.goal_tolerance))


class ArmAction:
    def __init__(self, node):
        self.node = node
        self.active = None
        self.session = None
        self.owner = None
        self.handoff = False
        self.manager = {}
        self.grasp = None
        # Own callback group: the 30 Hz bridge tick shares the node's default group and, when one tick
        # outlasts its period, starves this subscription, so every goal aborts as "heartbeat expired".
        node.create_subscription(String, "/deux_sim/behavior_status", self.heartbeat, 1,
                                 callback_group=MutuallyExclusiveCallbackGroup())
        self.sim_server = ActionServer(node, RunSimSkill, SIM_ACTION, self.execute,
                                       goal_callback=self.accept, cancel_callback=lambda _: CancelResponse.ACCEPT)
        self.server = ActionServer(node, Follow, ARM_ACTION, self.execute,
                                   goal_callback=self.accept, cancel_callback=lambda _: CancelResponse.ACCEPT)

    def heartbeat(self, msg):
        try:
            sample = json.loads(msg.data)
            if (sample["runtime"].get("session") == self.session and not sample["fault"]
                    and abs(time.time() - sample["timestamp"]) < 1):
                self.grasp = sample.get("grasp")
                self.manager = dict(episode=sample["episode_id"], state=sample["manager_state"],
                                    revision=sample["list_revision"], plan_id=sample["plan"].get("plan_id"),
                                    session=self.session, composite="child_step" in sample["plan"],
                                    step=sample["plan"].get("child_step", sample["plan"].get("step", "")),
                                    received=time.monotonic())
                self.handoff = sample["runtime"].get("handoff", False)
                self.owner = sample["runtime"].get("request_id")
                self.last_heartbeat = time.monotonic()
        except (KeyError, TypeError, ValueError, AttributeError):
            return

    def accept(self, goal):
        if (not self.session or self.node.teleop != "off" or time.monotonic() - self.node.last_sample > 2
                or not (goal.step and goal.plan_id if isinstance(goal, RunSimSkill.Goal) else valid(goal))
                or not self.node.tool_slot.acquire(blocking=False)):
            return GoalResponse.REJECT
        self.accepted = time.monotonic(), self.session
        return GoalResponse.ACCEPT

    async def execute(self, handle):
        try:
            future = Future()
            self.serial = None
            self.active = (handle, future)
            result = await future
            if result.get("cancelled"):
                handle.canceled()
            elif result.get("error"):
                handle.abort()
            else:
                handle.succeed()
            if isinstance(handle.request, RunSimSkill.Goal):
                return RunSimSkill.Result(error_code=result.get("code", 0), error_string=result.get("error", ""),
                                          handoff=result.get("handoff", False),
                                          durations_json=json.dumps(result.get("durations", [])),
                                          result_json=json.dumps(result.get("value")))
            return Follow.Result(error_code=result.get("code", 0), error_string=result.get("error", ""))
        finally:
            self.active = None
            self.node.tool_slot.release()

    def command(self):
        if not self.active or self.active[1].done():
            return None
        handle, _ = self.active
        queued, session = self.accepted
        cmd = dict(serial=self.serial, handoff=self.handoff, cancel=handle.is_cancel_requested, queued=queued, session=session,
                   abort="Teleop active" if self.node.teleop != "off" else "")
        if not cmd["cancel"]:
            # Never dispatch an unowned goal. An action request can arrive before its heartbeat.
            if self.owner != bytes(handle.goal_id.uuid).hex() or time.monotonic() - self.last_heartbeat > 1:
                if self.serial is None and time.monotonic() - queued < 1:
                    return None
                cmd["abort"] = "Manager heartbeat expired or goal ownership lost"
        if self.serial is None and not cmd["cancel"]:
            goal = handle.request
            if isinstance(goal, RunSimSkill.Goal):
                cmd.update(step=goal.step, plan_id=goal.plan_id)
                return cmd
            tolerances = {v.name: v.position for v in goal.goal_tolerance}
            cmd.update(trajectory=positions(goal.trajectory), grace=seconds(goal.goal_time_tolerance) or 2.,
                       tolerance=[tolerances.get(n) or .035 for n in goal.trajectory.joint_names])
        return cmd

    def update(self, reply, stamp):
        if not self.active or self.active[1].done() or reply is None:
            return
        handle, future = self.active
        if "serial" not in reply:
            future.set_result(reply)
            return
        self.serial = reply["serial"]
        if isinstance(handle.request, RunSimSkill.Goal):
            handle.publish_feedback(RunSimSkill.Feedback(runtime_json=json.dumps(reply.get("runtime", {}))))
            return
        if "actual" not in reply:
            return
        feedback = Follow.Feedback(joint_names=handle.request.trajectory.joint_names)
        feedback.header.stamp = stamp
        feedback.actual.positions = reply["actual"]
        feedback.desired.positions = reply["desired"]
        feedback.error.positions = [d-a for d, a in zip(reply["desired"], reply["actual"])]
        sec, ns = divmod(round(reply["elapsed"] * 1e9), 10**9)
        for point in (feedback.actual, feedback.desired, feedback.error):
            point.time_from_start.sec = sec
            point.time_from_start.nanosec = ns
        handle.publish_feedback(feedback)

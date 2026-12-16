"""Run inside an isolated simulator bridge. Moves both simulated arms."""
import json
import os
import time

import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory as Follow
from deux_sim_msgs.srv import SyncSkillList
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectoryPoint

if not os.getenv("DEUX_HOST_DIR"):
    raise SystemExit("Run inside the dedicated simulation bridge")
rclpy.init()
node = rclpy.create_node("check_sim_arm_action")
client = ActionClient(node, Follow, "/arm/deux_arm_controller/follow_joint_trajectory")
state, joints, samples, behavior = [], {}, [], []
node.create_subscription(String, "/deux_sim/behavior_status", lambda m: behavior.append(json.loads(m.data)), 10)
commands = node.create_client(SyncSkillList, "/deux_sim/sync_skill_list")
node.create_subscription(String, "/state/status", lambda m: state.append(json.loads(m.data)),
                         QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
node.create_subscription(JointState, "/arm/joint_states",
                         lambda m: joints.update(zip(m.name, m.position)), 10)


def wait(predicate):
    deadline = time.monotonic() + 12
    while not predicate():
        assert time.monotonic() < deadline, (state[-1:], behavior[-1:], joints)
        rclpy.spin_once(node, timeout_sec=.1)


def done(future):
    wait(future.done)
    return future.result()


def send(names, target, seconds=1):
    goal = Follow.Goal()
    goal.trajectory.joint_names = names
    goal.trajectory.points = [JointTrajectoryPoint(positions=target, time_from_start=Duration(sec=seconds))]
    return done(client.send_goal_async(goal, feedback_callback=lambda m: samples.append(m.feedback)))


try:
    assert client.wait_for_server(timeout_sec=10)
    wait(lambda: state and len(joints) == 14 and behavior and behavior[-1].get("episode_id"))
    assert state[-1] == dict(mode="standby", hand_type="deux", teleop="off")
    right, left = "arm_r_joint1", "arm_l_joint1"
    assert not send(["lift_joint"], [0.]).accepted
    assert not send([right, right], [0., 0.]).accepted
    assert not send([right], [float("nan")]).accepted
    assert not send([right], [0.], -1).accepted
    bad = send([right], [999.])
    assert not bad.accepted or done(bad.get_result_async()).status == GoalStatus.STATUS_ABORTED
    home = [joints[right], joints[left]]
    goal = send([right, left], [home[0]+.18, home[1]-.18])
    assert not goal.accepted or done(goal.get_result_async()).status == GoalStatus.STATUS_ABORTED
    assert not samples and max(abs(joints[n]-p) for n,p in zip([right, left],home)) < .035

    def submit_moves(plan_id, moves):
        revision = behavior[-1]["list_revision"] + 1
        req = SyncSkillList.Request(episode_id=behavior[-1]["episode_id"], robot_id="deux",
                                    plan_id=plan_id, list_revision=revision,
                                    mode="execute_list" if moves else "clear_and_stop",
                                    steps=[json.dumps(dict(skill="move_joints", side=side, joint_names=[name],
                                                           positions=[pos], seconds=seconds))
                                           for side, name, pos, seconds in moves])
        reply = done(commands.call_async(req))
        assert reply.accepted, reply.message
        wait(lambda: behavior[-1]["list_revision"] == revision)

    submit_moves("arm-track", [("right", right, home[0]+.08, 1), ("left", left, home[1]-.08, 1)])
    wait(lambda: behavior[-1]["plan"].get("state") == "succeeded")
    wait(lambda: abs(joints[right]-home[0]-.08) < .035 and abs(joints[left]-home[1]+.08) < .035)
    submit_moves("arm-return", [("left", left, home[1], 8)])
    wait(lambda: behavior[-1]["runtime"].get("request_id") and abs(joints[left]-home[1]+.08) > .003)
    assert not send([right], [home[0]]).accepted
    submit_moves("arm-stop", [])
    wait(lambda: behavior[-1]["manager_state"] == "idle")
    teleop = rclpy.create_node("teleop")
    try:
        wait(lambda: state[-1]["teleop"] == "controller")
        assert not send([right], [home[0]]).accepted
    finally:
        teleop.destroy_node()
    wait(lambda: state[-1]["teleop"] == "off")
    print("Validation, ownership, joint tracking, exclusive access, stop and teleop passed.")
finally:
    node.destroy_node()
    rclpy.shutdown()

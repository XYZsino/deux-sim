"""Run in an isolated --standalone simulator bridge with a separate --manager."""
import json
import os
import time

import rclpy
from deux_sim_msgs.srv import GetPlan, SubmitPlan, SyncSkillList
from geometry_msgs.msg import PoseStamped
from rosidl_runtime_py.convert import message_to_ordereddict
from sensor_msgs.msg import JointState
from std_msgs.msg import String

assert os.getenv("DEUX_HOST_DIR")
rclpy.init()
node = rclpy.create_node("check_manager")
sync = node.create_client(SyncSkillList, "/deux_sim/sync_skill_list")
query = node.create_client(GetPlan, "/deux_sim/get_plan")
samples, joints, tool = [], {}, {}
node.create_subscription(String, "/deux_sim/behavior_status", lambda m: samples.append(json.loads(m.data)), 10)
node.create_subscription(JointState, "/arm/joint_states", lambda m: joints.update(zip(m.name, m.position)), 1)
node.create_subscription(String, "/deux_sim/tool_status", lambda m: tool.update(json.loads(m.data)), 1)


poses = []
node.create_subscription(PoseStamped, "/deux/right/ee_pose", lambda m: poses.append(m.pose), 1)


def wait(predicate):
    end = time.monotonic() + 10
    while not predicate():
        assert time.monotonic() < end, (samples[-1:], tool)
        rclpy.spin_once(node, timeout_sec=.05)


def call(client, req):
    f = client.call_async(req)
    wait(f.done)
    return f.result()


def send(n, steps, accepted=True, timeout=0.):
    reply = call(sync, SyncSkillList.Request(episode_id=episode, robot_id="deux", plan_id=f"arm-{n}",
                 list_revision=n, mode="execute_list" if steps else "clear_and_stop", steps=steps, skill_timeout_sec=timeout))
    assert reply.accepted == accepted, reply.message


def state(n):
    reply = call(query, GetPlan.Request(episode_id=episode, plan_id=f"arm-{n}"))
    assert reply.found, reply.status_json
    return json.loads(reply.status_json)["state"]


def move(delta, seconds):
    return json.dumps(dict(skill="move_joints", side="right", joint_names=[name],
                           positions=[home+delta], seconds=seconds))


try:
    assert sync.wait_for_service(timeout_sec=10) and query.wait_for_service(timeout_sec=10)
    wait(lambda: samples and samples[-1]["runtime"].get("feedback_fresh") and len(joints) == 14 and tool.get("session"))
    episode = samples[-1]["episode_id"]
    n = samples[-1]["list_revision"] + 1
    name = "arm_r_joint1"
    home = joints[name]
    send(n, [move(.2, 8), "unknown/right/cola"], False)
    send(n, [move(.2, 8)])
    wait(lambda: tool.get("running", {}).get("name") == "FollowJointTrajectory")
    send(n+1, [move(-.09, 1)])
    send(n+1, [move(-.09, 1)])
    wait(lambda: samples[-1]["plan"].get("state") == "succeeded")
    assert state(n) == "preempted" and state(n+1) == "succeeded"
    assert any(s["manager_state"] == "preempting" for s in samples)
    wait(lambda: abs(joints[name] - (home-.09)) < .035)
    send(n, [move(.2, 8)], False)
    send(n+2, [move(.19, 8)])
    wait(lambda: tool.get("running", {}).get("name") == "FollowJointTrajectory")
    send(n+3, [])
    wait(lambda: samples[-1]["manager_state"] == "idle" and not tool["running"])
    assert state(n+2) == "interrupted" and state(n+3) == "succeeded"
    names = [f"arm_r_joint{i}" for i in range(1, 8)]
    points = [dict(positions=[joints[k] for k in names], time_from_start=dict(sec=i, nanosec=0)) for i in (0, 1)]
    points[-1]["positions"][0] = home
    trajectory = json.dumps(dict(skill="execute_trajectory", side="right",
                                 trajectory=dict(joint_names=names, points=points)))
    send(n+4, [trajectory, move(.04, 1)])
    wait(lambda: samples[-1]["plan"].get("completed") == 2)
    assert state(n+4) == "succeeded"
    # Cross the two action types within one plan and persist measured results.
    wait(lambda: poses)
    wrist = json.dumps(dict(skill="move_wrist", side="right",
                            target=message_to_ordereddict(poses[-1]), seconds=.5))
    close = json.dumps(dict(skill="close_gripper", side="right"))
    release = json.dumps(dict(skill="set_gripper", side="right", close=False))
    send(n+5, [wrist, close, release, move(.01, 1)])
    wait(lambda: samples[-1]["plan"].get("completed") == 4)
    assert state(n+5) == "succeeded"
    results = samples[-1]["plan"]["step_results"]
    assert "measured" in results["0"] and "contacts" in results["2"]

    # No server on this isolated test port. Exercise a pending inference, then revoke it.
    vla = json.dumps(dict(skill="groot_pick", target="cola", port=59194))
    tools = [f"{action}/{side}/{kind}" for action in ("pick", "align_pick", "place", "align_place", "grasp")
             for side in ("left", "right") for kind in ("cola", "gopizza")]
    send(n+6, [vla, *tools, "deliver_order"])
    wait(lambda: samples[-1]["runtime"].get("operation") == "groot_reset")
    send(n+7, [move(.02, 1)])
    wait(lambda: samples[-1]["plan"].get("list_revision") == n+7 and samples[-1]["manager_state"] == "idle")
    assert state(n+6) == "preempted" and state(n+7) == "succeeded"
    send(n+8, [vla, move(.04, 1)], timeout=1.)
    wait(lambda: samples[-1]["manager_state"] == "recovering")
    assert state(n+8) == "failed" and samples[-1]["plan"]["completed"] == 0
    assert "timeout" in samples[-1]["plan"]["error"].lower()
    lift = json.dumps(dict(skill="move_joints", side="right", joint_names=["lift_joint"],
                           positions=[-.02], seconds=.5))
    send(n+9, [release, lift])
    wait(lambda: samples[-1]["list_revision"] == n+9 and samples[-1]["manager_state"] == "idle")
    assert state(n+9) == "succeeded"
    assert abs(samples[-1]["plan"]["step_results"]["1"]["measured"][0] + .02) < .035
    # Both plan APIs must share the same execution slot, episode and journal.
    legacy = node.create_client(SubmitPlan, "/deux_sim/submit_plan")
    assert legacy.wait_for_service(timeout_sec=5)
    old, new = f"legacy-{n}", f"replacement-{n}"
    assert call(legacy, SubmitPlan.Request(plan_id=old, steps=[vla])).accepted
    wait(lambda: samples[-1]["runtime"].get("operation") == "groot_reset")
    assert not call(legacy, SubmitPlan.Request(plan_id=new, steps=[release])).accepted
    replace = SubmitPlan.Request(plan_id=new, steps=[release], replaces_plan_id=old)
    assert call(legacy, replace).accepted
    wait(lambda: samples[-1]["plan"].get("plan_id") == new and samples[-1]["manager_state"] == "idle")
    assert samples[-1]["plan"]["state"] == "succeeded"
    assert samples[-1]["plan"]["previous"]["state"] == "preempted"
    assert samples[-1]["list_revision"] == n+9 and call(legacy, replace).accepted
    send(n+10, ["delivery/snapshot"], False)
    send(n+10, ["deliver_order"])
    wait(lambda: samples[-1]["plan"].get("child_step", "").startswith("navigate/"))
    plan = samples[-1]["plan"]
    assert plan["step"] == "deliver_order" and plan["children"]["0"][-1] == "verify_order"
    assert plan["child_results"]["0"]["0"]["track"]
    send(n+11, ["grasp/right/cola"])
    wait(lambda: samples[-1]["plan"].get("child_step") == "align_pick/right/cola")
    assert state(n+10) == "preempted"
    assert samples[-1]["plan"]["children"]["0"] == ["align_pick/right/cola", "pick/right/cola"]
    send(n+12, [])
    wait(lambda: state(n+12) == "succeeded")
    assert state(n+11) == "interrupted"
    print("Composite delivery, grasp, child results and cancellation passed.")
    print("Independent manager passed: mixed skills, results, preemption, VLA cancellation, timeout and recovery.")
finally:
    node.destroy_node()
    rclpy.shutdown()

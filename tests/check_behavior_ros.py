"""Run against a fresh, dedicated ROS bridge and simulator. Moves the right arm."""
import json
import time

import rclpy
from deux_sim_msgs.srv import GetPlan, SyncSkillList
from std_msgs.msg import String


def wait_for(predicate, timeout=15):
    deadline = time.monotonic() + timeout
    while not predicate():
        assert time.monotonic() < deadline, sample
        rclpy.spin_once(node, timeout_sec=0.1)


def call(client, request):
    assert client.wait_for_service(timeout_sec=10), client.srv_name
    future = client.call_async(request)
    wait_for(future.done)
    return future.result()


def sync(revision, stop=False, steps=None):
    req = SyncSkillList.Request(episode_id=episode, robot_id="deux",
                                plan_id=f"test-{revision}", list_revision=revision,
                                mode="clear_and_stop" if stop else "execute_list",
                                steps=[] if stop else (steps or ["align_pick/right/cola"]))
    return call(commands, req)


def state(revision):
    response = call(query, GetPlan.Request(episode_id=episode, plan_id=f"test-{revision}"))
    assert response.found, response.status_json
    return json.loads(response.status_json)["state"]


rclpy.init()
node = rclpy.create_node("check_behavior_ros")
sample = {}
try:
    commands = node.create_client(SyncSkillList, "/deux_sim/sync_skill_list")
    query = node.create_client(GetPlan, "/deux_sim/get_plan")
    node.create_subscription(String, "/deux_sim/behavior_status",
                             lambda msg: sample.update(json.loads(msg.data)), 10)
    wait_for(lambda: "episode_id" in sample)
    assert sample["manager_state"] == "idle" and sample["list_revision"] == -1, sample
    episode = sample["episode_id"]
    assert sync(1).accepted
    wait_for(lambda: sample["plan"].get("state") == "running")
    assert sync(2).accepted
    wait_for(lambda: state(1) == "preempted")
    assert sync(2).accepted
    assert not sync(1).accepted
    start = time.monotonic()
    assert sync(3, stop=True).accepted
    print("Stop service round trip (ms)", round((time.monotonic() - start) * 1000, 1))
    wait_for(lambda: state(3) == "succeeded")
    assert state(2) == "interrupted"
    assert state(3) == "succeeded"
    wait_for(lambda: sample["list_revision"] == 3 and sample["manager_state"] == "idle")
    assert not sync(2).accepted
    # Return to the packaged demonstration's initial base pose before alignment.
    mixed = [
        json.dumps(dict(skill="navigate_to", x=4.91, y=-10.055, yaw=.015)),
        json.dumps(dict(skill="navigate_to", x=4.94, y=-10.055, yaw=0.)),
        json.dumps(dict(skill="set_gripper", side="right", close=False)),
        "align_pick/right/cola",
    ]
    assert sync(4, steps=mixed).accepted
    wait_for(lambda: sample["plan"].get("plan_id") == "test-4" and sample["plan"]["state"] in ("succeeded", "failed"), timeout=45)
    assert state(4) == "succeeded"
    plan = sample["plan"]
    assert plan["completed"] == len(mixed)
    assert abs(plan["step_results"]["1"]["measured"][0] - 4.94) < .025
    assert not plan["step_results"]["2"]["contacts"]
    print("ROS plan replacement, lookup, heartbeat and stop passed.")
finally:
    node.destroy_node()
    rclpy.shutdown()

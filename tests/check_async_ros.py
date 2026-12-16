"""Run with an isolated fresh simulator and ROS bridge. Moves the right wrist."""
import json
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from deux_sim_msgs.srv import GetPlan, SyncSkillList
from rosidl_runtime_py.convert import message_to_ordereddict

rclpy.init()
node = rclpy.create_node("check_async_planner")
samples = []
poses = []
node.create_subscription(String, "/deux_sim/behavior_status",
                         lambda msg: samples.append((time.monotonic(), json.loads(msg.data))), 10)
node.create_subscription(PoseStamped, "/deux/right/ee_pose", lambda msg: poses.append(msg.pose), 1)
commands = node.create_client(SyncSkillList, "/deux_sim/sync_skill_list")
query = node.create_client(GetPlan, "/deux_sim/get_plan")


def wait(predicate, timeout=10):
    until = time.monotonic() + timeout
    while not predicate():
        assert time.monotonic() < until, samples[-1:]
        rclpy.spin_once(node, timeout_sec=.05)


def call(client, req):
    future = client.call_async(req)
    wait(future.done, 5)
    return future.result()


def submit(rev, steps):
    req = SyncSkillList.Request(episode_id=episode, robot_id="deux", plan_id=f"async-{rev}",
                                list_revision=rev, mode="execute_list" if steps else "clear_and_stop",
                                steps=steps)
    response = call(commands, req)
    assert response.accepted, response.message


def state(rev):
    result = call(query, GetPlan.Request(episode_id=episode, plan_id=f"async-{rev}"))
    assert result.found
    return json.loads(result.status_json)["state"]


def runtime():
    return samples[-1][1].get("runtime", {})


try:
    assert commands.wait_for_service(timeout_sec=10) and query.wait_for_service(timeout_sec=10)
    wait(lambda: poses and samples and "episode_id" in samples[-1][1])
    episode = samples[-1][1]["episode_id"]
    assert samples[-1][1]["list_revision"] == -1
    target = message_to_ordereddict(poses[-1])
    target["position"]["z"] += .035
    step = json.dumps(dict(skill="move_to_pose", side="right", target=target))
    submit(1, [step])
    wait(lambda: runtime().get("planner_state") in ("warming_up", "planning"))
    assert state(1) == "running"
    first = runtime()["request_id"]
    submit(2, [step])
    wait(lambda: state(1) == "preempted")
    wait(lambda: runtime().get("request_id") not in (None, first))
    wait(lambda: runtime().get("planner_state") == "planning", 240)
    started = time.monotonic()
    submit(3, [])
    latency = time.monotonic() - started
    wait(lambda: state(3) == "succeeded")
    assert state(2) == "interrupted" and state(3) == "succeeded"
    assert latency < 2
    submit(4, [step])
    wait(lambda: samples[-1][1].get("plan", {}).get("plan_id") == "async-4" and
         samples[-1][1]["plan"]["state"] in ("succeeded", "failed"), 300)
    assert state(4) == "succeeded", runtime()
    assert state(2) == "interrupted"
    assert all(s["manager_state"] != "unavailable" for _, s in samples)
    gap = max(b[0] - a[0] for a, b in zip(samples, samples[1:]))
    assert gap < 2
    print(f"Replacement, stop and restart passed. Stop reply {latency:.3f}s, max sample gap {gap:.3f}s")
finally:
    node.destroy_node()
    rclpy.shutdown()

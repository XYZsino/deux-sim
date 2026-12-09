"""Exercise the six manipulation services on a fresh running café scene."""
from copy import deepcopy
import json
import math
import numpy as np
import time

import rclpy
from deux_sim_msgs.srv import CloseGripper, ExecuteTrajectory, LocalizeObject, MoveToPose, PlanMotion, SolveIK
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import String


def check(node):
    poses, states = [], []
    node.create_subscription(PoseStamped, "/deux/right/ee_pose", poses.append, 1)
    samples = []
    running = ""

    def status(msg):
        nonlocal running
        running = json.loads(msg.data)["running"].get("name", "")

    def joint_state(msg):
        states.append(msg)
        if running == "execute_trajectory/right":
            samples.append(msg)

    node.create_subscription(String, "/deux_sim/tool_status", status, 10)
    node.create_subscription(JointState, "/deux/joint_states", joint_state, 10)

    def wait(predicate):
        deadline = time.monotonic() + 12
        while not predicate():
            assert time.monotonic() < deadline, "Observation timed out"
            rclpy.spin_once(node, timeout_sec=.2)

    def call(name, service, ok=True, **kwargs):
        client = node.create_client(service, "/deux_sim/" + name)
        try:
            assert client.wait_for_service(timeout_sec=10), name
            future = client.call_async(service.Request(**kwargs))
            rclpy.spin_until_future_complete(node, future, timeout_sec=310)
            assert future.done(), name
            result = future.result()
            assert result.success == ok, (name, result.message)
            print(name, result.message, flush=True)
            return result
        finally:
            node.destroy_client(client)

    wait(lambda: poses and states)
    original = deepcopy(poses[-1].pose)
    goal = deepcopy(original)
    goal.position.z += .035
    arm = dict(side="right", target=goal)
    solution = call("solve_ik", SolveIK, **arm)
    traj = call("plan_motion", PlanMotion, **arm).trajectory
    assert len(solution.joints) == 7 and len(traj.points) > 2
    print("optimized waypoints:", len(traj.points), flush=True)
    invalid = deepcopy(traj)
    invalid.points[1].time_from_start = invalid.points[0].time_from_start
    call("execute_trajectory", ExecuteTrajectory, ok=False, side="right", trajectory=invalid)
    call("execute_trajectory", ExecuteTrajectory, side="right", trajectory=traj)
    assert len(samples) >= 3
    times = np.array([p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 for p in traj.points])
    expected = np.array([p.positions for p in traj.points])
    stamps = np.array([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for m in samples])
    observed = np.array([[m.position[m.name.index(n)] for n in traj.joint_names] for m in samples])
    reference = np.stack([np.interp(stamps - stamps[0], times, column) for column in expected.T], axis=1)
    rms = np.sqrt(np.mean((reference - observed)**2))
    assert rms < .05, rms
    print(f"simulation duration {times[-1]:.3f}s, sampled joint tracking RMS {rms:.4f} rad")
    poses.clear()
    wait(lambda: poses)
    def distance(p, q):
        return math.dist([p.x,p.y,p.z], [q.x,q.y,q.z])
    error = distance(poses[-1].pose.position, goal.position)
    print("wrist translation error (mm):", round(error * 1000, 2))
    assert error < .012
    call("move_to_pose", MoveToPose, side="right", target=original)
    poses.clear()
    wait(lambda: poses)
    assert distance(poses[-1].pose.position, original.position) < .012
    unreachable = deepcopy(goal)
    unreachable.position.x = 50.
    call("solve_ik", SolveIK, ok=False, side="right", target=unreachable)
    finger = "right_hand_index_joint_1"
    def angle():
        msg = states[-1]
        return msg.position[msg.name.index(finger)]
    before = angle()
    call("close_gripper", CloseGripper, side="right")
    states.clear()
    wait(lambda: states)
    travel = abs(angle() - before)
    print("index finger travel (rad):", round(travel, 3))
    assert travel > .15
    call("localize_object", LocalizeObject, ok=False, object="unknown", camera="zed2i_left")
    call("localize_object", LocalizeObject, ok=False, object="cola", camera="zed2i_left")
    loc = call("localize_object", LocalizeObject, object="cola", camera="left_wrist_rgb")
    assert loc.pixels > 0 and all(math.isfinite(v) for v in (loc.position.x, loc.position.y, loc.position.z))
    print("cola in base_link:", loc.position, "pixels:", loc.pixels)


if __name__ == "__main__":
    rclpy.init()
    node = rclpy.create_node("check_manipulation")
    try:
        check(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

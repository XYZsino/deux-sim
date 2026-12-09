"""Run against a fresh DEUX scene and its ROS bridge in an isolated domain."""
import json
import time

import rclpy
from deux_sim_msgs.srv import Grasp, Tool
from std_msgs.msg import String


def check():
    node = rclpy.create_node("check_grasp_service")
    client = node.create_client(Grasp, "/deux_sim/grasp")
    assert client.wait_for_service(timeout_sec=20)

    def request(side="right", object="cola"):
        return client.call_async(Grasp.Request(side=side, object=object))

    def tool(action):
        client = node.create_client(Tool, "/deux_sim/" + action)
        assert client.wait_for_service(timeout_sec=10)
        return client.call_async(Tool.Request(side="right", object="cola"))

    def response(future):
        rclpy.spin_until_future_complete(node, future, timeout_sec=60)
        assert future.done(), "Timed out waiting for grasp response"
        return future.result()

    try:
        assert not response(request(side="both")).success
        samples = []
        node.create_subscription(String, "/deux_sim/tool_status",
                                 lambda msg: samples.append(json.loads(msg.data)), 10)
        first = request()
        deadline = time.monotonic() + 20
        while not any(s["running"].get("name") == "grasp/right/cola" for s in samples):
            assert time.monotonic() < deadline and not first.done(), "Grasp never observed running"
            rclpy.spin_once(node, timeout_sec=0.2)
        assert not response(tool("align_place")).success and not first.done()
        done = response(first)
        assert done.success and done.message == "finished", done.message
        failure = response(request())
        assert not failure.success and "Release held objects" in failure.message, failure.message
    finally:
        node.destroy_node()


if __name__ == "__main__":
    rclpy.init()
    try:
        check()
    finally:
        rclpy.shutdown()

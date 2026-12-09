"""Run the four individual tool services from a fresh DEUX scene."""
import rclpy
from deux_sim_msgs.srv import Tool


if __name__ == "__main__":
    rclpy.init()
    node = rclpy.create_node("check_tool_services")
    try:
        for action in ("align_pick", "pick", "align_place", "place"):
            client = node.create_client(Tool, "/deux_sim/" + action)
            assert client.wait_for_service(timeout_sec=20), action
            future = client.call_async(Tool.Request(side="right", object="cola"))
            rclpy.spin_until_future_complete(node, future, timeout_sec=90)
            assert future.done(), action
            result = future.result()
            assert result.success and result.message == "finished", (action, result.message)
    finally:
        node.destroy_node()
        rclpy.shutdown()

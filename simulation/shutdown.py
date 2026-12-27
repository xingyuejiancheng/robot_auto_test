"""Stop managed nodes while Gazebo and TF are still available."""
import rclpy
from nav2_msgs.srv import ManageLifecycleNodes

rclpy.init()
node = rclpy.create_node("regression_shutdown")
for group in ("navigation", "localization"):
    client = node.create_client(ManageLifecycleNodes, f"/lifecycle_manager_{group}/manage_nodes")
    if client.wait_for_service(timeout_sec=10.):
        result = client.call_async(ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.SHUTDOWN))
        rclpy.spin_until_future_complete(node, result, timeout_sec=20.)
        if not result.done() or not result.result().success:
            print("Failed to shut down", group)
    else:
        print("Missing lifecycle service", group)
node.destroy_node()
rclpy.shutdown()

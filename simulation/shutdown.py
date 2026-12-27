"""Discover both lifecycle services before taking down any Nav2 components."""
import os
from pathlib import Path
import re
import signal
import sys
import time

import rclpy
from nav2_msgs.srv import ManageLifecycleNodes

rclpy.init()
node = rclpy.create_node("regression_shutdown")
clients = {
    group: node.create_client(ManageLifecycleNodes, f"/lifecycle_manager_{group}/manage_nodes")
    for group in ("navigation", "localization")
}
try:
    for group, client in clients.items():
        if not client.wait_for_service(timeout_sec=10.):
            print("Missing lifecycle service", group)
            continue
        request = ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.SHUTDOWN)
        result = client.call_async(request)
        rclpy.spin_until_future_complete(node, result, timeout_sec=20.)
        if not result.done() or not result.result().success:
            print("Failed to shut down", group)
finally:
    node.destroy_node()
    rclpy.shutdown()

# Let Gazebo stop publishing sensor callbacks before tearing down the ROS bridge.
log = Path(os.environ["RESULTS_DIR"]) / "gazebo.log"
match = re.search(r"\[gz-\d+\]: process started with pid \[(\d+)\]", log.read_text())
if match:
    server = int(match[1])
    try:
        if os.getpgid(server) == int(sys.argv[1]):
            os.kill(server, signal.SIGINT)
            for _ in range(60):
                if f"finished cleanly [pid {server}]" in log.read_text():
                    break
                time.sleep(0.1)
    except ProcessLookupError:
        pass

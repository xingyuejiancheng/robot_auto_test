"""Opt-in Nav2 action adapter for isolated simulation."""
import json
import math
import signal
import sys
from time import monotonic


def navigate(cfg, emit):
    import rclpy
    from action_msgs.msg import GoalStatus
    from nav2_msgs.action import NavigateToPose
    from rclpy.action import ActionClient
    from rclpy.parameter import Parameter
    from tf2_ros import Buffer, TransformListener

    rclpy.init(args=[])
    node = rclpy.create_node(cfg["namespace"], parameter_overrides=[
        Parameter("use_sim_time", value=cfg.get("useSimTime", True))])
    client = ActionClient(node, NavigateToPose, cfg["action"])
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    stopping = False

    def stop(*_):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGTERM, stop)

    def wait(future, deadline):
        while not future.done():
            if stopping or monotonic() >= deadline:
                raise TimeoutError("Nav2 action deadline")
            rclpy.spin_once(node, timeout_sec=0.05)
        return future.result()

    try:
        if not client.wait_for_server(timeout_sec=cfg.get("startupMs", 20000) / 1000):
            raise RuntimeError("Nav2 unavailable")
        emit("environment_ready", {"transport": "nav2"})
        for line in sys.stdin:
            step = json.loads(line)
            req = step["request"]
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = cfg["frame"]
            goal.pose.header.stamp = node.get_clock().now().to_msg()
            pose = goal.pose.pose
            pose.position.x, pose.position.y = float(req["x"]), float(req["y"])
            pose.orientation.z = math.sin(req["yaw"] / 2)
            pose.orientation.w = math.cos(req["yaw"] / 2)
            start = monotonic()
            deadline = start + step["timeoutMs"] / 1000 - 0.25
            future = client.send_goal_async(goal)
            emit("sent", req)
            handle = wait(future, deadline)
            out = dict(command="navigate", requestId=req["requestId"], status="REJECTED")
            if handle.accepted:
                try:
                    result = wait(handle.get_result_async(), deadline)
                except TimeoutError:
                    rclpy.spin_until_future_complete(node, handle.cancel_goal_async(), timeout_sec=1.5)
                    raise
                out["status"] = {GoalStatus.STATUS_SUCCEEDED: "SUCCEEDED",
                                 GoalStatus.STATUS_CANCELED: "CANCELLED",
                                 GoalStatus.STATUS_ABORTED: "ABORTED"}.get(result.status, "UNKNOWN")
                if out["status"] == "SUCCEEDED":
                    tf = buffer.lookup_transform(cfg["frame"], cfg.get("baseFrame", "base_link"), rclpy.time.Time())
                    pos = tf.transform.translation
                    out["positionErrorM"] = math.hypot(pos.x - req["x"], pos.y - req["y"])
            out["durationSec"] = monotonic() - start
            emit("received", out)
    finally:
        listener.unregister()
        client.destroy()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

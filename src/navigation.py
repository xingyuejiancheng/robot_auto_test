"""Opt-in Nav2 action adapter for isolated simulation."""
import json
import math
import signal
import sys
from time import monotonic, sleep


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

    base = cfg.get("baseFrame", "base_link")
    observed = []
    truth = []

    def collect_truth(message):
        p = message.pose.pose.position
        q = message.pose.pose.orientation
        stamp = message.header.stamp
        t = stamp.sec + stamp.nanosec * 1e-9
        if not truth or t - truth[-1][0] >= 0.04:
            yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            truth.append([t, p.x, p.y, yaw])
    plugin = None

    def collect(message):
        pos = message.pose.pose.position
        stamp = message.header.stamp
        t = stamp.sec + stamp.nanosec * 1e-9
        if not observed or t - observed[-1][0] >= 0.05:
            observed.append((t, pos.x, pos.y))

    try:
        startup = monotonic() + cfg.get("startupMs", 20000) / 1000
        if cfg.get("expectedPlugin"):
            from lifecycle_msgs.srv import GetState
            from rcl_interfaces.srv import GetParameters
            from nav_msgs.msg import Odometry
            from rclpy.qos import qos_profile_sensor_data
            node.create_subscription(Odometry, "/odom", collect, qos_profile_sensor_data)
            if cfg.get("simGroundTruth"):
                node.create_subscription(Odometry, "/truth", collect_truth, qos_profile_sensor_data)
            for name in ("controller_server", "bt_navigator", "docking_server"):
                state = node.create_client(GetState, "/" + name + "/get_state")
                while monotonic() < startup:
                    if state.wait_for_service(timeout_sec=0.25):
                        reply = wait(state.call_async(GetState.Request()), startup)
                        if reply.current_state.label == "active":
                            break
                        rclpy.spin_once(node, timeout_sec=0.2)
                        sleep(0.2)
                else:
                    raise TimeoutError(name + " not active")
            params = node.create_client(GetParameters, "/controller_server/get_parameters")
            if not params.wait_for_service(timeout_sec=5):
                raise RuntimeError("Controller parameters unavailable")
            request = GetParameters.Request(names=["FollowPath.plugin"])
            plugin = wait(params.call_async(request), startup).values[0].string_value
            if plugin != cfg["expectedPlugin"]:
                raise RuntimeError("Unexpected controller " + plugin)
            while len(observed) < 2 or not buffer.can_transform(cfg["frame"], base, rclpy.time.Time()):
                if monotonic() > startup:
                    raise TimeoutError("Waiting for odometry and map transform")
                rclpy.spin_once(node, timeout_sec=0.1)
        if not client.wait_for_server(timeout_sec=max(0., startup-monotonic())):
            raise RuntimeError("Nav2 unavailable")
        emit("environment_ready", {"transport": "nav2", "plugin": plugin})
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
            observed.clear()
            truth.clear()
            sim_start = node.get_clock().now().nanoseconds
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
                    q = tf.transform.rotation
                    yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
                    out["endPose"] = [pos.x, pos.y, yaw]
                    out["yawErrorRad"] = abs(math.remainder(yaw-req["yaw"], math.tau))
                    out["positionErrorM"] = math.hypot(pos.x - req["x"], pos.y - req["y"])
            if plugin:
                elapsed = (node.get_clock().now().nanoseconds-sim_start) / 1e9
                length = sum(math.hypot(b[1]-a[1], b[2]-a[2])
                             for a, b in zip(observed, observed[1:]))
                out.update(plugin=plugin, simSec=elapsed, pathLengthM=length,
                           odomSamples=len(observed), trajectory=observed,
                           moved=elapsed > 0 and len(observed) >= 2 and length > 0.15)
            if cfg.get("simGroundTruth"):
                if len(truth) < 2:
                    raise RuntimeError("No Gazebo world trajectory")
                _, x, y, yaw = truth[-1]
                out.update(worldTrajectory=truth, worldErrorM=math.hypot(x-req["x"], y-req["y"]),
                           worldYawErrorRad=abs(math.remainder(yaw-req["yaw"], math.tau)))
            out["durationSec"] = monotonic() - start
            emit("received", out)
    finally:
        listener.unregister()
        client.destroy()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

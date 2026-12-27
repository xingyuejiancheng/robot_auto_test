"""Nav2 FollowPath port. Gazebo localization is explicit, no local fallback."""

from math import sin, cos, radians, atan2
import signal
import subprocess
import time
import yaml
import rclpy
from rclpy.action import ActionClient
from lifecycle_msgs.srv import ChangeState
from lifecycle_msgs.msg import Transition
from nav2_msgs.action import FollowPath
from geometry_msgs.msg import (
    PoseStamped,
    PoseArray,
    Pose,
    TransformStamped,
    TwistStamped,
)
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster
from ..algorithms.planning import PARTS
from ..algorithms.vehicle import BASE, OFFSET, MAIN


def parameters(objects):
    parts = []
    for i, _, x, l, w in PARTS:
        parts.extend(
            [float(i == 6), float(x - OFFSET if i == 3 else x), float(l), float(w)]
        )
    return {
        "controller_server": {
            "ros__parameters": {
                "controller_frequency": 10.0,
                "enable_stamped_cmd_vel": True,
                "odom_topic": "odom",
                "controller_plugins": ["Tow"],
                "goal_checker_plugins": ["stop"],
                "progress_checker_plugins": ["progress"],
                "failure_tolerance": 1.5,
                "Tow": {
                    "plugin": "regression::TowController",
                    "model": [BASE, OFFSET, MAIN, radians(32)],
                    "parts": parts,
                    "boxes": [float(v) for obj in objects for v in obj[1:]],
                },
                "stop": {
                    "plugin": "nav2_controller::SimpleGoalChecker",
                    "xy_goal_tolerance": 0.17,
                    "yaw_goal_tolerance": 0.15,
                    "stateful": False,
                },
                "progress": {
                    "plugin": "nav2_controller::SimpleProgressChecker",
                    "required_movement_radius": 0.25,
                    "movement_time_allowance": 150.0,
                },
            }
        },
        "local_costmap": {
            "local_costmap": {
                "ros__parameters": {
                    "global_frame": "odom",
                    "robot_base_frame": "base_link",
                    "rolling_window": True,
                    "width": 96,
                    "height": 96,
                    "resolution": 0.5,
                    "update_frequency": 10.0,
                    "transform_tolerance": 1.0,
                    "plugins": ["inflation"],
                    "inflation": {"plugin": "nav2_costmap_2d::InflationLayer"},
                }
            }
        },
    }


def orient(q, a):
    q.z = sin(a / 2)
    q.w = cos(a / 2)


class Navigation:
    def __init__(self, out, objects):
        path = out / "nav2.yaml"
        path.write_text(yaml.safe_dump(parameters(objects)))
        self.log = (out / "nav2.log").open("w")
        self.server = subprocess.Popen(
            [
                "/opt/ros/jazzy/lib/nav2_controller/controller_server",
                "--ros-args",
                "--params-file",
                str(path),
            ],
            stdout=self.log,
            stderr=subprocess.STDOUT,
        )
        rclpy.init()
        self.node = rclpy.create_node("towing_mission")
        self.tf = TransformBroadcaster(self.node)
        self.obs = self.node.create_publisher(PoseArray, "airport/obstacles", 1)
        self.odom = self.node.create_publisher(Odometry, "odom", 1)
        self.node.create_subscription(TwistStamped, "cmd_vel", self.receive, 1)
        self.client = ActionClient(self.node, FollowPath, "follow_path")
        self.goal = self.result = self.latest = None
        self.count = 0

    def receive(self, msg):
        self.latest = msg
        self.count += 1

    def publish(self):
        x, y, t = self.pose
        stamp = self.node.get_clock().now().to_msg()
        frames = []
        for parent, child, px, py, ang in [
            ("odom", "base_link", x, y, t),
            ("base_link", "aircraft", -OFFSET, 0.0, self.joint),
        ]:
            frame = TransformStamped()
            frame.header.frame_id = parent
            frame.header.stamp = stamp
            frame.child_frame_id = child
            frame.transform.translation.x = px
            frame.transform.translation.y = py
            orient(frame.transform.rotation, ang)
            frames.append(frame)
        self.tf.sendTransform(frames)
        odom = Odometry()
        odom.header = frames[0].header
        odom.child_frame_id = "base_link"
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        orient(odom.pose.pose.orientation, t)
        odom.twist.twist.linear.x = self.speed
        self.odom.publish(odom)
        obs = PoseArray()
        obs.header = odom.header
        for px, py in self.points:
            p = Pose()
            p.position.x = px
            p.position.y = py
            obs.poses.append(p)
        self.obs.publish(obs)
        return stamp

    def wait(self, condition, seconds=15):
        deadline = time.monotonic() + seconds
        while not condition():
            if self.server.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError("Nav2 action or lifecycle timeout, inspect nav2.log")
            self.publish()
            rclpy.spin_once(self.node, timeout_sec=0.025)

    def start(self, route):
        self.pose = (0.0, 0.0, 0.0)
        self.speed = self.joint = 0.0
        self.points = []
        service = self.node.create_client(ChangeState, "controller_server/change_state")
        self.wait(service.service_is_ready)
        for transition in (
            Transition.TRANSITION_CONFIGURE,
            Transition.TRANSITION_ACTIVATE,
        ):
            req = ChangeState.Request()
            req.transition.id = transition
            reply = service.call_async(req)
            self.wait(reply.done)
            if not reply.result().success:
                raise RuntimeError("Nav2 lifecycle failure")
        self.wait(self.client.server_is_ready)
        goal = FollowPath.Goal()
        goal.controller_id = "Tow"
        goal.goal_checker_id = "stop"
        goal.progress_checker_id = "progress"
        goal.path.header.frame_id = "odom"
        goal.path.header.stamp = self.publish()
        for x, y, t in route:
            point = PoseStamped()
            point.header = goal.path.header
            point.pose.position.x = x
            point.pose.position.y = y
            orient(point.pose.orientation, t)
            goal.path.poses.append(point)
        reply = self.client.send_goal_async(goal)
        self.wait(reply.done)
        self.goal = reply.result()
        if not self.goal.accepted:
            raise RuntimeError("Nav2 rejected route")
        self.result = self.goal.get_result_async()

    def control(self, pose, joint, speed, points):
        self.pose, self.joint, self.speed, self.points = pose, joint, speed, points
        stamp = self.publish()

        def current():
            if self.result.done():
                return True
            if not self.latest:
                return False
            s = self.latest.header.stamp
            return (s.sec, s.nanosec) >= (stamp.sec, stamp.nanosec)

        self.wait(current, 4)
        if self.result.done():
            result = self.result.result()
            if result.status != 4 or result.result.error_code:
                raise RuntimeError(f"Nav2 failed {result}")
            return 0.0, 0.0, True
        twist = self.latest.twist
        return twist.linear.x, atan2(BASE * twist.angular.z, twist.linear.x), False

    def close(self):
        try:
            if self.goal and self.result and not self.result.done():
                self.goal.cancel_goal_async()
                self.wait(self.result.done, 3)
        finally:
            self.server.send_signal(signal.SIGINT)
            try:
                self.server.wait(timeout=6)
            except subprocess.TimeoutExpired:
                self.server.kill()
                self.server.wait()
            self.log.close()
            self.node.destroy_node()
            rclpy.shutdown()

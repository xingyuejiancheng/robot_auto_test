"""Measure steering geometry and vehicle motion in Gazebo, without Nav2."""
import json
import math
import statistics
import sys
from pathlib import Path
from time import monotonic

import rclpy
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from model import BASE, TRACK, RADIUS


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def main():
    folder = Path(sys.argv[1])
    rclpy.init(args=[])
    node = rclpy.create_node("steering_check")
    pub = node.create_publisher(Twist, "/cmd_vel", 1)
    poses, joints = [], []

    def truth(msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        poses.append([stamp(msg), p.x, p.y, yaw])

    def measure(msg):
        if joints and stamp(msg) < joints[-1]["time"] + .02:
            return
        data = dict(zip(msg.name, msg.position))
        for key, value in zip(msg.name, msg.velocity):
            if key.endswith("_spin"):
                data[key] = value
        data["time"] = stamp(msg)
        joints.append(data)

    node.create_subscription(Odometry, "/truth", truth, qos_profile_sensor_data)
    node.create_subscription(JointState, "/joint_states", measure, qos_profile_sensor_data)
    deadline = monotonic() + 60

    def tick():
        if monotonic() > deadline:
            raise TimeoutError(f"Gazebo samples: {len(poses)} poses, {len(joints)} joint states")
        rclpy.spin_once(node, timeout_sec=.05)

    results = {}
    try:
        while not (poses and joints and pub.get_subscription_count()):
            tick()
        for label, speed, yaw_rate, seconds in [
                ("straight", .4, 0., 2.), ("left", .4, .15, 5.),
                ("right", .4, -.15, 5.), ("stop", 0., 0., 1.5)]:
            cmd = Twist()
            cmd.linear.x = speed
            cmd.angular.z = yaw_rate
            start = poses[-1][0]
            sent = -1
            while poses[-1][0] < start + seconds:
                if poses[-1][0] - sent > .05:
                    pub.publish(cmd)
                    sent = poses[-1][0]
                tick()
            # Allow up to 3 s for the steering reversal. Check the complete
            # steady-state interval so transient startup cannot hide a bad servo.
            cut = start + (3.0 if yaw_rate else .7)
            window = [p for p in poses if p[0] >= cut]
            selected = [j for j in joints if j["time"] >= cut]
            if len(window) < 10 or len(selected) < 10:
                raise RuntimeError("Insufficient telemetry")
            angles = {k: statistics.median(j[k] for j in selected)
                      for k in ("left_steer", "right_steer", "rear_left_spin", "rear_right_spin",
                                "front_left_spin", "front_right_spin")}
            a,b = window[0],window[-1]
            yaw = math.remainder(b[3]-a[3], math.tau)
            dist = math.hypot(b[1]-a[1], b[2]-a[2])
            expected = {}
            if yaw_rate:
                radius = speed/yaw_rate
                for side, offset in (("left", -TRACK/2), ("right", TRACK/2)):
                    expected[side+"_steer"] = math.atan(BASE/(radius+offset))
                    expected["rear_"+side+"_spin"] = (speed+offset*yaw_rate)/RADIUS
                actual = dist/(2*math.sin(yaw/2)) if abs(yaw) > .001 else None
                passed = (actual is not None and abs(actual-radius) < .08*abs(radius)
                          and all(abs(sample[k]-v) < (.02 if "steer" in k else .15)
                                  for sample in selected for k,v in expected.items()))
            else:
                actual = radius = None
                passed = abs(yaw) < .04 and abs(dist/(b[0]-a[0])-speed) < .04
            passed &= all(angles[s+"_spin"] > 1 if speed else abs(angles[s+"_spin"]) < .1
                          for s in ("front_left", "front_right", "rear_left", "rear_right"))
            results[label] = dict(command=[speed,yaw_rate], start=start, steadyFrom=cut, end=b[0], measured=angles, expected=expected,
                                  radiusM=actual, expectedRadiusM=radius, yawDelta=yaw,
                                  travelM=dist, passed=passed)
            print(label, results[label], flush=True)
    finally:
        pub.publish(Twist())
        (folder/"drive.json").write_text(json.dumps(dict(results=results, truth=poses, joints=joints)))
        node.destroy_node()
        rclpy.shutdown()
    if not all(row["passed"] for row in results.values()):
        raise SystemExit(1)


if __name__ == "__main__":
    main()

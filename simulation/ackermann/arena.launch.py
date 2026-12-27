"""Launch one isolated, locally generated world, optionally with Nav2."""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    output = Path(os.environ["RESULTS_DIR"])
    navigation = os.environ.get("ACK_MODE") == "navigation"
    topics = [
        "/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
        "/joints@sensor_msgs/msg/JointState[gz.msgs.Model",
        "/truth@nav_msgs/msg/Odometry[gz.msgs.Odometry",
        "/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry",
        "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
    ]
    if navigation:
        topics.extend(["/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
                       "/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V"])
    processes = [
        ExecuteProcess(cmd=["gz", "sim", "-s", "-r", str(output / "arena.sdf")]),
        Node(package="ros_gz_bridge", executable="parameter_bridge", arguments=topics,
             remappings=[("/joints", "/joint_states")]),
    ]
    if navigation:
        processes += [
            Node(package="tf2_ros", executable="static_transform_publisher",
                 arguments=["--x", "0.45", "--z", "0.61", "--frame-id", "base_link",
                            "--child-frame-id", "laser"]),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(
                str(Path(get_package_share_directory("nav2_bringup")) / "launch/bringup_launch.py")),
                launch_arguments={"map": str(output / "arena.yaml"), "use_sim_time": "True",
                                  "params_file": str(output / "params.yaml"),
                                  "use_composition": "False", "autostart": "True"}.items()),
        ]
    return LaunchDescription(processes)

"""Launch the existing isolated Gazebo batch from a ROS 2 Jazzy shell."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration

ROOT = Path(__file__).resolve().parents[3]


def start(context):
    profile = Path(LaunchConfiguration("profile").perform(context)).resolve()
    case = LaunchConfiguration("case").perform(context)
    return [
        ExecuteProcess(
            cwd=str(ROOT),
            cmd=["bash", "examples/gazebo.sh", "airport", "--profile", str(profile)]
            + ([] if case == "all" else [case]),
            output="screen",
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "case",
                default_value="arrival",
                choices=[
                    "arrival",
                    "crossing",
                    "closed",
                    "angle",
                    "load",
                    "rtk_loss",
                    "blind",
                    "all",
                ],
            ),
            DeclareLaunchArgument(
                "profile",
                default_value=str(ROOT / "simulation/airport/config/sim.json"),
            ),
            OpaqueFunction(function=start),
        ]
    )

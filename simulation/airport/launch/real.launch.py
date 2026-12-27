"""Observe real sensors, optionally including a site-provided sensor-only launch."""

from pathlib import Path
import sys

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    Shutdown,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

ROOT = Path(__file__).resolve().parents[3]


def start(context):
    from simulation.airport.application.profile import load

    path = Path(LaunchConfiguration("profile").perform(context)).resolve()
    output = LaunchConfiguration("output").perform(context)
    drivers = LaunchConfiguration("drivers").perform(context)
    replay = LaunchConfiguration("replay").perform(context) == "true"
    load(path, "real")
    if replay and drivers:
        raise ValueError("Bag replay cannot start live drivers")
    actions = []
    if drivers:
        source = Path(drivers).resolve(strict=True)
        actions.append(
            IncludeLaunchDescription(PythonLaunchDescriptionSource(str(source)))
        )
    actions.append(
        ExecuteProcess(
            cwd=str(ROOT),
            cmd=[
                sys.executable,
                "-m",
                "simulation.airport.application.shadow",
                "--profile",
                str(path),
            ]
            + (["--replay"] if replay else [])
            + (["--output", str(Path(output).resolve())] if output else []),
            output="screen",
            on_exit=[Shutdown(reason="observer exited")],
        )
    )
    return actions


def generate_launch_description():
    if str(ROOT) not in sys.path:
        sys.path.insert(0, str(ROOT))
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "profile", description="Measured vehicle JSON, no simulation defaults"
            ),
            DeclareLaunchArgument(
                "output", default_value="", description="New JSONL file, default stdout"
            ),
            DeclareLaunchArgument(
                "drivers", default_value="", description="Sensor-only .launch.py file"
            ),
            DeclareLaunchArgument(
                "replay", default_value="false", choices=["true", "false"]
            ),
            OpaqueFunction(function=start),
        ]
    )

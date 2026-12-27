"""Derive a single-controller profile from the installed Jazzy configuration."""
import json
from pathlib import Path
import sys
import yaml

plugins = {"stock": "nav2_mppi_controller::MPPIController", "bicycle": "regression::Controller"}
name = sys.argv[1]
plugin = plugins[name]
directory = Path(sys.argv[2])
params = yaml.safe_load(Path("/opt/ros/jazzy/share/nav2_bringup/params/nav2_params.yaml").read_text())
# Allow the planner to acknowledge actions under software-rendered, CPU-only Gazebo.
params["bt_navigator"]["ros__parameters"]["default_server_timeout"] = 1000
amcl = params["amcl"]["ros__parameters"]
amcl.update(set_initial_pose=True, initial_pose={"x": -2., "y": -0.5, "z": 0., "yaw": 0.})
server = params["controller_server"]["ros__parameters"]
server.update(controller_frequency=10., controller_plugins=["FollowPath"])
server["general_goal_checker"].update(xy_goal_tolerance=0.14, yaw_goal_tolerance=0.25)
server["progress_checker"].update(required_movement_radius=0.15, movement_time_allowance=15.)
if name == "stock":
    follow = server["FollowPath"]
    assert follow["plugin"] == plugin
    follow.update(model_dt=0.1, time_steps=20, batch_size=384, visualize=False,
                  vx_max=0.45, vx_min=-0.10, vx_std=0.12, motion_model="Ackermann")
    follow["AckermannConstraints"]["min_turning_r"] = 2.37
    # Max yaw rate at full speed is 0.45 / 2.37 rad/s. Avoid sampling spin-in-place commands.
    follow.update(wz_max=0.19, wz_std=0.10)
    follow["GoalAngleCritic"].update(threshold_to_consider=1.4, cost_weight=6.0)
    follow["GoalCritic"]["cost_weight"] = 9.0
else:
    server["FollowPath"] = dict(plugin=plugin, samples=384, horizon=20, seed=17,
                                wheelbase=1., max_steering=0.4, steering_rate=0.3,
                                max_speed=0.45, temperature=0.35)
(directory / "params.yaml").write_text(yaml.safe_dump(params))
target = json.loads(Path("examples/nav2.json").read_text())
target.update(expectedPlugin=plugin, startupMs=150000)
(directory / "target.json").write_text(json.dumps(target, indent=2))
scenario = json.loads(Path("scenarios", sys.argv[3] + ".json").read_text())
scenario["expected"].update(plugin=plugin, moved=True)
(directory / "mission.json").write_text(json.dumps(scenario, indent=2))

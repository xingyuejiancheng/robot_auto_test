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
ackermann = sys.argv[4:5] == ["ackermann"]
if ackermann:
    from ackermann.model import BASE, MIN_RADIUS, generate
    generate(directory)
    amcl.update(base_frame_id="base_link", update_min_a=0.05, update_min_d=0.08,
                alpha1=0.05, alpha2=0.05, alpha3=0.05, alpha4=0.05)
    params["collision_monitor"]["ros__parameters"]["base_frame_id"] = "base_link"
    for layer in ("local_costmap", "global_costmap"):
        grid = params[layer][layer]["ros__parameters"]
        grid.pop("robot_radius", None)
        grid["inflation_layer"]["inflation_radius"] = 1.45
        grid["footprint"] = "[[-0.20,-0.45],[1.22,-0.45],[1.22,0.45],[-0.20,0.45]]"
    params["local_costmap"]["local_costmap"]["ros__parameters"].update(width=6, height=6)
    params["planner_server"]["ros__parameters"]["GridBased"] = dict(
        plugin="nav2_smac_planner::SmacPlannerHybrid", minimum_turning_radius=MIN_RADIUS,
        motion_model_for_search="DUBIN", angle_quantization_bins=72, tolerance=0.15,
        allow_unknown=False, max_planning_time=2.0)
    if name == "stock":
        follow["AckermannConstraints"]["min_turning_r"] = MIN_RADIUS
        follow["CostCritic"]["consider_footprint"] = True
        # Let the optimizer see curvature before the remaining Dubins path becomes infeasible.
        follow.update(time_steps=35, batch_size=640, prune_distance=3.0, temperature=0.16)
        follow["PathAlignCritic"].update(offset_from_furthest=5, use_path_orientations=True)
        follow["PathAngleCritic"].update(max_angle_to_furthest=0.12, offset_from_furthest=8)
        follow["GoalAngleCritic"].update(threshold_to_consider=3.0, cost_weight=3.5)
        follow["GoalCritic"].update(threshold_to_consider=3.0)
    else:
        server["FollowPath"]["wheelbase"] = BASE
(directory / "params.yaml").write_text(yaml.safe_dump(params))
target = json.loads(Path("examples/nav2.json").read_text())
target.update(expectedPlugin=plugin, startupMs=150000)
if ackermann:
    target["simGroundTruth"] = True
(directory / "target.json").write_text(json.dumps(target, indent=2))
scenario = json.loads(Path("scenarios", sys.argv[3] + ".json").read_text())
scenario["expected"].update(plugin=plugin, moved=True)
if ackermann:
    scenario["limits"]["worldErrorM"] = 0.25
    scenario["limits"]["worldYawErrorRad"] = 0.25
(directory / "mission.json").write_text(json.dumps(scenario, indent=2))

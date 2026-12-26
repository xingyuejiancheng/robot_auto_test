#!/usr/bin/env bash
# Run from the repo root in a sourced ROS 2 Jazzy terminal.
set -eo pipefail
export ROS_DOMAIN_ID=31
export TURTLEBOT3_MODEL=waffle
ros2 pkg prefix nav2_bringup >/dev/null
ros2 launch nav2_bringup tb3_simulation_launch.py headless:=True use_rviz:=False \
  x_pose:=-2.0 y_pose:=-0.5 >gazebo.log 2>&1 &
launch_pid=$!
trap 'kill -INT "$launch_pid" 2>/dev/null || true' EXIT
for attempt in {1..90}; do
  kill -0 "$launch_pid"
  if ros2 lifecycle get /amcl 2>/dev/null | grep -q '^active'; then break; fi
  sleep 1
done
timeout 20 ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
  "{header: {frame_id: map}, pose: {pose: {position: {x: -2.0, y: -0.5}, orientation: {w: 1.0}}}}"
timeout 30 ros2 topic echo /amcl_pose --once >/dev/null
dir=$(node run.mjs external scenarios/navigation.json examples/nav2.json) || { echo "$dir"; exit 1; }
node verify-report.mjs "$dir" external scenarios/navigation.json examples/nav2.json
echo "$dir/index.html"

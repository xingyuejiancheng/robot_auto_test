#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")/../.."
source /opt/ros/jazzy/setup.bash
source simulation/process_group.sh
export GZ_PARTITION="drive_$$" ROS_DOMAIN_ID=31 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ACK_MODE=physics LIBGL_ALWAYS_SOFTWARE=1 LP_NUM_THREADS=2
mkdir -p results
RESULTS_DIR=$(mktemp -d "$PWD/results/drive.XXXXXXXX")
export RESULTS_DIR
chmod 755 "$RESULTS_DIR"
echo "$RESULTS_DIR"
python3 simulation/ackermann/model.py "$RESULTS_DIR" --physics-only
gz sdf -k "$RESULTS_DIR/arena.sdf"
setsid ros2 launch "$PWD/simulation/ackermann/arena.launch.py" > "$RESULTS_DIR/gazebo.log" 2>&1 &
pid=$!
stop_drive() {
  stop_launch_group "$pid"
  touch "$RESULTS_DIR/shutdown.log"
  python3 simulation/check_exit.py "$RESULTS_DIR" || exit 1
}
trap stop_drive EXIT
trap 'exit 130' INT TERM
status=0
python3 simulation/ackermann/measure.py "$RESULTS_DIR" || status=$?
if [[ -s "$RESULTS_DIR/drive.json" && $status -eq 0 ]]; then
  python3 simulation/ackermann/replay.py "$RESULTS_DIR"
fi
exit "$status"

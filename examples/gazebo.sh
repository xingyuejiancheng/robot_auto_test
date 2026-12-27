#!/bin/bash
# One process group per run, so launch children cannot leak into the next profile.
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
export AMENT_PREFIX_PATH="/opt/regression:$AMENT_PREFIX_PATH"
export LD_LIBRARY_PATH="/opt/regression/lib:$LD_LIBRARY_PATH"
export ROS_DOMAIN_ID=31 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export LIBGL_ALWAYS_SOFTWARE=1 GZ_PARTITION="regression_$$" LP_NUM_THREADS=2
profile=${1:-stock}
case "$profile" in stock|bicycle) ;; *) echo "Use stock or bicycle" >&2; exit 2;; esac
mkdir -p results
export RESULTS_DIR=$(mktemp -d "$PWD/results/$profile.XXXXXXXX")
chmod 755 "$RESULTS_DIR"
echo "Run: $RESULTS_DIR"
GZ_REAL=$(command -v gz)
export GZ_REAL
wrapper=$(mktemp -d)
printf '#!/bin/sh\nexec python3 "$GZ_WAIT" "$@"\n' > "$wrapper/gz"
chmod +x "$wrapper/gz"
export GZ_WAIT="$PWD/simulation/gz-wait.py"
export PATH="$wrapper:$PATH"
mission=${2:-navigation}
case "$mission" in navigation|bend) ;; *) echo "Use navigation or bend" >&2; exit 2;; esac
python3 simulation/profile.py "$profile" "$RESULTS_DIR" "$mission"
target="$RESULTS_DIR/target.json"
scenario="$RESULTS_DIR/mission.json"
setsid ros2 launch nav2_bringup tb3_simulation_launch.py headless:=True use_rviz:=False use_composition:=False \
  params_file:="$RESULTS_DIR/params.yaml" x_pose:=-2.0 y_pose:=-0.5 >"$RESULTS_DIR/gazebo.log" 2>&1 &
pid=$!
stop_sim() {
  timeout 65 python3 simulation/shutdown.py >"$RESULTS_DIR/shutdown.log" 2>&1 || echo "Lifecycle shutdown failed" >>"$RESULTS_DIR/shutdown.log"
  kill -INT -- "-$pid" 2>/dev/null || true
  for i in {1..40}; do
    kill -0 -- "-$pid" 2>/dev/null || break
    sleep 0.25
  done
  kill -TERM -- "-$pid" 2>/dev/null || true
  wait "$pid" || true
  kill -KILL -- "-$pid" 2>/dev/null || true
  unlink "$wrapper/gz"
  rmdir "$wrapper"
  if grep -Eq 'process has died|Segmentation fault|SIGSEGV' "$RESULTS_DIR/gazebo.log" || test -s "$RESULTS_DIR/shutdown.log"; then
    echo "Inspect $RESULTS_DIR/gazebo.log and shutdown.log" >&2
    exit 1
  fi
}
trap stop_sim EXIT
trap 'exit 130' INT TERM
dir=$(node run.mjs external "$scenario" "$target") || {
  tail -30 "$RESULTS_DIR/gazebo.log"
  cat "$dir/nav2-0.json"
  exit 1
}
node verify-report.mjs "$dir" external "$scenario" "$target"
echo "$dir/index.html"

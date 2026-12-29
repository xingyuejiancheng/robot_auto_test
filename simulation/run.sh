#!/bin/bash
# One process group per run, so launch children cannot leak into the next profile.
set -eo pipefail
cd "$(dirname "$0")/.."
usage() {
  cat <<'USAGE'
Usage: bash simulation/run.sh [stock|bicycle] [navigation|bend]
       bash simulation/run.sh ackermann drive
       bash simulation/run.sh ackermann [stock|bicycle] [navigation|bend|turn]
       bash simulation/run.sh airport [CASE ...]
Defaults: stock navigation. Airport runs seven forward cases by default.
Use airport pushback for ten bidirectional cases, airport all for all 17.
Use airport cycle for a continuous MuJoCo trial (see docs/airport.md).
Use airport stand for continuous Gazebo service with camera docking and MPPI.
See docs/airport.md for aircraft assets and case names.
USAGE
}

case ${1:-} in
  --help|-h) usage; exit 0 ;;
  airport) vehicle=airport; shift ;;
  ackermann) vehicle=ackermann; shift ;;
  *) vehicle=tb3 ;;
esac

if [[ $vehicle == ackermann && ${1:-} == drive ]]; then
  if (( $# != 1 )); then usage >&2; exit 2; fi
  exec bash simulation/ackermann/drive.sh
fi
if [[ $vehicle != airport ]]; then
  profile=${1:-stock}
  mission=${2:-navigation}
  if (( $# > 2 )) || [[ $profile != stock && $profile != bicycle ]]; then
    usage >&2; exit 2
  fi
  case "$vehicle/$mission" in
    tb3/navigation|tb3/bend|ackermann/navigation|ackermann/bend|ackermann/turn) ;;
    *) usage >&2; exit 2 ;;
  esac
fi
if [[ $vehicle == airport && ${1:-} == stand ]]; then
  shift
  export LIBGL_ALWAYS_SOFTWARE=1 LP_NUM_THREADS=2
  exec python3 -u -m simulation.airport.application.stand "$@"
fi

if [[ $vehicle == airport && ${1:-} == cycle ]]; then
  shift
  exec python3 -m simulation.airport.application.cycle "$@"
fi
if [[ $vehicle == airport && ${1:-} == route ]]; then
  shift
  exec python3 -m simulation.airport.application.route "$@"
fi

source /opt/ros/jazzy/setup.bash
source simulation/process_group.sh
export AMENT_PREFIX_PATH="/opt/regression:$AMENT_PREFIX_PATH"
export LD_LIBRARY_PATH="/opt/regression/lib:$LD_LIBRARY_PATH"
export ROS_DOMAIN_ID=31 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export LIBGL_ALWAYS_SOFTWARE=1 GZ_PARTITION="regression_$$" LP_NUM_THREADS=2
if [[ $vehicle == airport ]]; then
  # A read-only checkout can be newer than the offline image's Nav2 library.
  if [[ ! -f /opt/regression/towing.sha256 ]] || ! sha256sum --check --quiet /opt/regression/towing.sha256; then
    work=$(mktemp -d)
    cmake -S simulation/controller -B "$work/build" -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$work/install"
    cmake --build "$work/build" -j1
    cmake --install "$work/build"
    export AMENT_PREFIX_PATH="$work/install:$AMENT_PREFIX_PATH"
    export LD_LIBRARY_PATH="$work/install/lib:$LD_LIBRARY_PATH"
  fi
  exec python3 -m simulation.airport.batch "$@"
fi
mkdir -p results
RESULTS_DIR=$(mktemp -d "$PWD/results/$profile.$vehicle.XXXXXXXX")
export RESULTS_DIR
chmod 755 "$RESULTS_DIR"
echo "Run: $RESULTS_DIR"
GZ_REAL=$(command -v gz)
export GZ_REAL
wrapper=$(mktemp -d)
printf '#!/bin/sh\nexec python3 "$GZ_WAIT" "$@"\n' > "$wrapper/gz"
chmod +x "$wrapper/gz"
export GZ_WAIT="$PWD/simulation/gz-wait.py"
export PATH="$wrapper:$PATH"
python3 simulation/profile.py "$profile" "$RESULTS_DIR" "$mission" "$vehicle"
target="$RESULTS_DIR/target.json"
scenario="$RESULTS_DIR/mission.json"
if [[ $vehicle == ackermann ]]; then
  export ACK_MODE=navigation
  launch=("$PWD/simulation/ackermann/arena.launch.py")
else
  launch=(nav2_bringup tb3_simulation_launch.py headless:=True use_rviz:=False use_composition:=False
          params_file:="$RESULTS_DIR/params.yaml" x_pose:=-2.0 y_pose:=-0.5)
fi
setsid ros2 launch "${launch[@]}" >"$RESULTS_DIR/gazebo.log" 2>&1 &
pid=$!
stop_sim() {
  timeout 75 python3 simulation/shutdown.py "$pid" >"$RESULTS_DIR/shutdown.log" 2>&1 || echo "Lifecycle shutdown failed" >>"$RESULTS_DIR/shutdown.log"
  stop_launch_group "$pid"
  unlink "$wrapper/gz"
  rmdir "$wrapper"
  python3 simulation/check_exit.py "$RESULTS_DIR" || exit 1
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

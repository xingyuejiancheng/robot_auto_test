# Each ros2 launch runs under setsid. Give the full group 10 s after INT
# and 2 s after TERM. A stuck leader must not block escalation to KILL.
stop_launch_group() {
  local group=$1 signal attempts i
  for signal in INT TERM KILL; do
    kill -"$signal" -- "-$group" 2>/dev/null || break
    case "$signal" in
      INT) attempts=40 ;;
      TERM) attempts=8 ;;
      KILL) break ;;
    esac
    for ((i=0; i<attempts; i++)); do
      kill -0 -- "-$group" 2>/dev/null || break 2
      sleep 0.25
    done
  done
  wait "$group" || true
}

#!/usr/bin/env bash
# Start the robot side. Then, in another terminal:  cd operator && claude --model claude-opus-5-5
#
#   scripts/run.sh sim             MuJoCo arm + cubes + bowl, MuJoCo window + camera window, rosbridge on :9090
#   scripts/run.sh real            the real follower (torque ON) + both cameras + camera window + rosbridge
#   scripts/run.sh real-readonly   real arm with torque OFF: state + cameras only, every move refused
#   scripts/run.sh remote          the follower + cameras on the Raspberry Pi (start `python -m rtele.host` there
#                                  first; `--mode readonly` there = a dry run, every move refused)
#   scripts/run.sh probe           read-only check of the real arm (no ROS): voltage, calibration, live angles
#   scripts/run.sh torque-off      make the real arm limp (hold it!) if the driver couldn't park it
#   scripts/run.sh selftest        scripted pick-and-place in the sim through the same controller (no LLM)
#   scripts/run.sh viewer          just the camera window (if you closed it)
#
# Extra arguments go to the arm node, e.g.  scripts/run.sh sim --no-viewer
# Ctrl-C stops everything. On the real arm Ctrl-C MOVES the arm: it drives back to the pose it started in, then
# switches the torque off (if it can't get back, the torque stays on and it tells you).
# Logs: the arm node prints here; logs/ has rosbridge.log, cameras.log, viewer.log.
set -eo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
source "$HERE/env.sh"
MODE="${1:-sim}"
shift || true
LOGS="$SO101_MCP/logs"
mkdir -p "$LOGS"

if [ ! -x "$SO101_PY" ] || [ ! -f "$SO101_MCP/ws/install/setup.bash" ]; then
  echo "Not set up yet: run scripts/setup.sh first."; exit 1
fi

OTHER_PIDS=()
cleanup() {
  trap - EXIT INT TERM
  for p in "${OTHER_PIDS[@]}"; do kill -INT "$p" 2>/dev/null || true; done
  sleep 1
  for p in "${OTHER_PIDS[@]}"; do kill -KILL "$p" 2>/dev/null || true; done
}

start_rosbridge() {
  # Bound to 127.0.0.1 so only this computer can reach the arm. call timeout 60 s: moves block until done.
  if (echo > /dev/tcp/127.0.0.1/9090) 2>/dev/null; then
    echo "port 9090 is already in use (an old rosbridge?). Stop it first."; exit 1
  fi
  ros2 launch rosbridge_server rosbridge_websocket_launch.xml address:=127.0.0.1 port:=9090 \
    default_call_service_timeout:=60.0 > "$LOGS/rosbridge.log" 2>&1 &
  OTHER_PIDS+=($!)
  for _ in $(seq 1 30); do
    (echo > /dev/tcp/127.0.0.1/9090) 2>/dev/null && return 0
    sleep 0.5
  done
  echo "rosbridge did not come up. Last lines of logs/rosbridge.log:"; tail -n 6 "$LOGS/rosbridge.log"
  if grep -q "undefined symbol" "$LOGS/rosbridge.log"; then
    echo; echo "Your ROS packages are from different syncs. See README.md -> Troubleshooting (update ros-lyrical-*)."
  fi
  exit 1
}

start_viewer() {   # after the arm node has had a few seconds to come up
  (sleep 5; exec "$SO101_PY" -m so101_mcp.viewer) > "$LOGS/viewer.log" 2>&1 &
  OTHER_PIDS+=($!)
}

banner() {
  cat <<EOF

  so101-mcp is up ($1). rosbridge: ws://127.0.0.1:9090
  Now, in another terminal:
      cd $SO101_MCP/operator && claude --model claude-opus-5-5
  and tell it what to do. SPACE in the camera window = stop the arm. Ctrl-C here = shut down.

EOF
}

case "$MODE" in
  sim)
    trap cleanup EXIT INT TERM
    start_rosbridge; start_viewer; banner "sim"
    # The arm node runs in the foreground, straight to this terminal: on Ctrl-C it must be able to finish its
    # shutdown (on the real arm: back to the start pose, then torque off) without a pipe breaking under it.
    "$SO101_PY" -m so101_mcp.arm_node --backend sim "$@" || true
    ;;
  real|real-readonly)
    trap cleanup EXIT INT TERM
    EXTRA=(); [ "$MODE" = real-readonly ] && EXTRA=(--no-torque)
    start_rosbridge
    "$SO101_PY" -m so101_mcp.camera_node > "$LOGS/cameras.log" 2>&1 &
    OTHER_PIDS+=($!)
    start_viewer; banner "$MODE"
    "$SO101_PY" -m so101_mcp.arm_node --backend real "${EXTRA[@]}" "$@" || true
    ;;
  remote)
    trap cleanup EXIT INT TERM
    start_rosbridge
    start_viewer; banner "remote: the arm on the Pi"
    echo "  To stop: Ctrl-C HERE first (the arm goes back to where it started), THEN Ctrl-C in the Pi's terminal"
    echo "  (it parks and switches the torque off). The other way round, the Pi parks without planning a route."
    echo
    "$SO101_PY" -m so101_mcp.arm_node --backend remote "$@" || true
    ;;
  probe)    exec "$SO101_PY" -m so101_mcp.real_backend probe "$@" ;;
  torque-off) exec "$SO101_PY" -m so101_mcp.real_backend torque-off ;;
  selftest) exec "$SO101_PY" "$SO101_MCP/scripts/selftest_sim.py" "$@" ;;
  viewer)   exec "$SO101_PY" -m so101_mcp.viewer ;;
  *) sed -n '2,16p' "$0"; exit 1 ;;
esac

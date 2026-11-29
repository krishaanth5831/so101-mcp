#!/usr/bin/env bash
# One-time set-up (safe to re-run): venv, SO-101 model, the service types, and a check of what's missing.
set -eo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$HERE/.." && pwd)"

if [ ! -f /opt/ros/lyrical/setup.bash ]; then
  echo "ROS 2 Lyrical not found in /opt/ros/lyrical."; exit 1
fi
if [ ! -d /opt/ros/lyrical/share/rosbridge_server ]; then
  echo "rosbridge is missing. Install it (asks for your password):"
  echo "    pkexec apt-get install -y ros-lyrical-rosbridge-suite"
  exit 1
fi

if [ ! -x "$ROOT/.venv/bin/python" ]; then
  echo "creating .venv (system Python + its ROS packages) ..."
  /usr/bin/python3 -m venv --system-site-packages "$ROOT/.venv"
fi
"$ROOT/.venv/bin/pip" install -q -r "$ROOT/requirements.txt"

if [ ! -f "$ROOT/assets/so101/so101_new_calib_camera.xml" ]; then
  echo "fetching the SO-101 model ..."
  bash "$HERE/fetch_so101.sh"
fi

source "$HERE/env.sh"
echo "building the service types ..."
(cd "$ROOT/ws" && colcon build --packages-select so101_mcp_interfaces \
   --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 > /dev/null)

command -v uvx > /dev/null || echo "WARNING: uvx not found; the MCP server (operator/.mcp.json) runs through uvx."
command -v claude > /dev/null || echo "WARNING: claude (Claude Code) not found on PATH."
echo "done. Try:  scripts/run.sh selftest     then  scripts/run.sh sim"

# Source me: the one environment every so101-mcp process runs in.
#
# ROS 2 Lyrical's rclpy is built for the SYSTEM Python (/usr/bin/python3, 3.14). The conda base python on PATH
# (miniforge, also 3.14) can't import it, and colcon would pick it up for the interface build. So conda is
# taken off PATH here and every Python process uses the repo venv (.venv, made from /usr/bin/python3 with
# --system-site-packages: rclpy, cv2, numpy, yaml from the system; mujoco + feetech-servo-sdk from pip).

SO101_MCP="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export SO101_MCP

# Drop conda from PATH and its python variables (harmless when conda isn't active).
PATH="$(printf '%s' "$PATH" | tr ':' '\n' | grep -v -e miniforge -e miniconda -e anaconda | paste -sd: -)"
export PATH
unset CONDA_PREFIX CONDA_DEFAULT_ENV CONDA_SHLVL PYTHONHOME PYTHONPATH

# ROS setup scripts read unset variables, so relax `set -u` while sourcing them.
_so101_had_u=0; case $- in *u*) _so101_had_u=1; set +u;; esac
source /opt/ros/lyrical/setup.bash
if [ -f "$SO101_MCP/ws/install/setup.bash" ]; then
  source "$SO101_MCP/ws/install/setup.bash"
fi
[ "$_so101_had_u" = 1 ] && set -u
unset _so101_had_u

# Keep all ROS traffic on this machine: nobody else on the network (uni Wi-Fi...) can see or drive the arm,
# and other ROS machines on the LAN don't leak into this graph. Change it if you want a second computer in.
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"

export SO101_PY="$SO101_MCP/.venv/bin/python"
export PYTHONPATH="$SO101_MCP${PYTHONPATH:+:$PYTHONPATH}"

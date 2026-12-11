#!/bin/bash
# Run a command in a clean environment that sources ONLY /opt/ros/jazzy and, if it
# has been built, this workspace: no conda, no virtual environment, no other workspace.
# Usage: ~/cram/ros_ws/scripts/run_clean.sh '<command line>'
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
exec env -i HOME="$HOME" USER="$USER" LOGNAME="$USER" SHELL=/bin/bash TERM="${TERM:-xterm}" LANG=C.UTF-8 \
  PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin \
  DISPLAY="$DISPLAY" WAYLAND_DISPLAY="$WAYLAND_DISPLAY" XDG_RUNTIME_DIR="$XDG_RUNTIME_DIR" \
  ROS_DOMAIN_ID="${ROS_DOMAIN_ID_CLEAN:-57}" ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  RCUTILS_COLORIZED_OUTPUT=0 PYTHONUNBUFFERED=1 \
  bash --noprofile --norc -c "source /opt/ros/jazzy/setup.bash
[ -f '$WS/install/setup.bash' ] && source '$WS/install/setup.bash'
cd '$WS'
$*"

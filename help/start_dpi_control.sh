#!/usr/bin/env bash
# Start the decoupled AnyPlug Control Center live DPI motion controller.
# Waits for BT goals from task_server and consumes /anyplug/perception/socket_target.
set -e
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
source "$ROOT/install/local_setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
exec ros2 run anyplug_control dpi_control_node "$@"

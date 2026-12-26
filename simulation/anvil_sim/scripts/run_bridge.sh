#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
command -v ros2 >/dev/null || { echo "Source your ROS 2 Humble setup.bash first."; exit 1; }
exec ros2 run ros_gz_bridge parameter_bridge --ros-args -p "config_file:=$ROOT/config/bridge.yaml"

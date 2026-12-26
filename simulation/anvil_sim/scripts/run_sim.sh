#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export IGN_GAZEBO_RESOURCE_PATH="$ROOT/models${IGN_GAZEBO_RESOURCE_PATH:+:$IGN_GAZEBO_RESOURCE_PATH}"
command -v ign >/dev/null || { echo "Gazebo Fortress (ign gazebo) is required."; exit 1; }
exec ign gazebo -r "$ROOT/worlds/sumo_training.sdf" "$@"

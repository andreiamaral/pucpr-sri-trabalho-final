#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
ROOT="$(cd -- "$(dirname -- "$0")" && pwd)"
python3 "$ROOT/scripts/prepare_simulation.py"
cd "$ROOT/nav2_ws"
colcon build --symlink-install --packages-select sri_nav2_mission
source install/setup.bash
python3 "$ROOT/scripts/run_simulation.py" "$@"

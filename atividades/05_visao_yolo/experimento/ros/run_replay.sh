#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
set -u
ROOT="$(realpath -- "$(dirname -- "$0")/..")"
RUNTIME=/home/andre/puc_simulators/a06_yolo_runtime_20261018
export PYTHONNOUSERSITE=1
export YOLO_CONFIG_DIR="$RUNTIME/ultralytics_config"
exec "$RUNTIME/venv/bin/python" "$ROOT/ros/run_replay.py" \
  --python "$RUNTIME/venv/bin/python" \
  --model "$ROOT/models/fine_tuned_best.pt" \
  --selection "$ROOT/ros/selection.json"

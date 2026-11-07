#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
ROOT="$(cd -- "$(dirname -- "$0")/experimento" && pwd)"
VISION_PYTHON="${SRI_VISION_PYTHON:-python3}"
export PYTHONNOUSERSITE=1
export YOLO_CONFIG_DIR="${YOLO_CONFIG_DIR:-$ROOT/.runtime/ultralytics}"
exec "$VISION_PYTHON" "$ROOT/ros/run_replay.py" \
  --python "$VISION_PYTHON" --model "$ROOT/models/fine_tuned_best.pt" \
  --selection "$ROOT/ros/selection.json"

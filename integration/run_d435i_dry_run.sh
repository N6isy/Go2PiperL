#!/usr/bin/env bash
set -euo pipefail

# ------------------------------ User settings ------------------------------
PROFILE="dog"
CONFIG_PATH="../vision/configs/runtime.yaml"
MODEL_PATH="../vision/weights/best.pt"
OUTPUT_PATH="output/d435i_dry_run"
PERCEPTION_TIMEOUT="2.0"
MAX_FORWARD="0.60"
MAX_LATERAL="0.60"
MAX_YAW_RATE="0.90"
SAVE_EVERY="10"
# ---------------------------------------------------------------------------

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

if ! command -v python >/dev/null 2>&1; then
  echo "Error: python is not available in the current shell." >&2
  echo "Activate the environment containing torch, ultralytics and pyrealsense2 first." >&2
  exit 2
fi

if ! python -c "import cv2, numpy, pyrealsense2, torch, ultralytics, yaml" >/dev/null 2>&1; then
  echo "Error: the current Python environment is missing a vision dependency." >&2
  echo "Install vision/requirements.txt or activate the prepared vision environment." >&2
  exit 2
fi

exec python trash_collection_pipeline.py \
  --profile "$PROFILE" \
  --config "$CONFIG_PATH" \
  --model "$MODEL_PATH" \
  --output "$OUTPUT_PATH" \
  --perception-timeout "$PERCEPTION_TIMEOUT" \
  --max-forward "$MAX_FORWARD" \
  --max-lateral "$MAX_LATERAL" \
  --max-yaw-rate "$MAX_YAW_RATE" \
  --save-every "$SAVE_EVERY"

#!/usr/bin/env bash
set -euo pipefail

# Run on the laptop after orin/run_rgbd_streamer.sh is ready on the Go2 Orin.
# ------------------------------ User settings ------------------------------
PROFILE="dog"
CONFIG_PATH="../vision/configs/runtime.yaml"
MODEL_PATH="../vision/weights/best.pt"
OUTPUT_PATH="output/orin_rgbd_dry_run"
ORIN_HOST="192.168.123.18"
ORIN_PORT="5601"
RGBD_TIMEOUT="5.0"
PERCEPTION_TIMEOUT="2.0"
MAX_FORWARD="0.60"
MAX_LATERAL="0.60"
MAX_YAW_RATE="0.90"
SAVE_EVERY="10"
# ---------------------------------------------------------------------------

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

if ! command -v python >/dev/null 2>&1; then
  echo "Error: python is not available; activate isaaclab first." >&2
  exit 2
fi

if ! python -c "import cv2, numpy, torch, ultralytics, yaml" >/dev/null 2>&1; then
  echo "Error: the current Python environment is missing a vision dependency." >&2
  exit 2
fi

exec python trash_collection_pipeline.py \
  --source network-rgbd \
  --profile "$PROFILE" \
  --config "$CONFIG_PATH" \
  --model "$MODEL_PATH" \
  --output "$OUTPUT_PATH" \
  --rgbd-host "$ORIN_HOST" \
  --rgbd-port "$ORIN_PORT" \
  --rgbd-timeout "$RGBD_TIMEOUT" \
  --perception-timeout "$PERCEPTION_TIMEOUT" \
  --max-forward "$MAX_FORWARD" \
  --max-lateral "$MAX_LATERAL" \
  --max-yaw-rate "$MAX_YAW_RATE" \
  --save-every "$SAVE_EVERY"

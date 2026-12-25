#!/usr/bin/env bash
set -euo pipefail

# ------------------------------ User settings ------------------------------
PROFILE="dog"
CONFIG_PATH="../vision/configs/runtime.yaml"
MODEL_PATH="../vision/weights/best.pt"
OUTPUT_PATH="output/orin_rgb_dry_run"
NETWORK_PORT="5600"
NETWORK_WIDTH="640"
NETWORK_HEIGHT="480"
# Approximate D435i RGB focal length at 640 x 480. Replace after calibration.
NETWORK_RGB_FX="615.0"
# RGB-only has no depth panel, so show the color overlay at full width.
VIEW_MODE="overlay"
# RGB-only has no trustworthy distance, so it must not request forward motion.
RGB_ONLY_FORWARD_SPEED="0.0"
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
  exit 2
fi

if ! command -v gst-launch-1.0 >/dev/null 2>&1; then
  echo "Error: gst-launch-1.0 is required to receive the Orin video stream." >&2
  exit 2
fi

if ! python -c "import cv2, numpy, torch, ultralytics, yaml" >/dev/null 2>&1; then
  echo "Error: the current Python environment is missing a vision dependency." >&2
  echo "Activate the prepared isaaclab environment first." >&2
  exit 2
fi

exec python trash_collection_pipeline.py \
  --source network-rgb \
  --profile "$PROFILE" \
  --config "$CONFIG_PATH" \
  --model "$MODEL_PATH" \
  --output "$OUTPUT_PATH" \
  --network-port "$NETWORK_PORT" \
  --network-width "$NETWORK_WIDTH" \
  --network-height "$NETWORK_HEIGHT" \
  --network-rgb-fx "$NETWORK_RGB_FX" \
  --view "$VIEW_MODE" \
  --rgb-only-forward-speed "$RGB_ONLY_FORWARD_SPEED" \
  --perception-timeout "$PERCEPTION_TIMEOUT" \
  --max-forward "$MAX_FORWARD" \
  --max-lateral "$MAX_LATERAL" \
  --max-yaw-rate "$MAX_YAW_RATE" \
  --save-every "$SAVE_EVERY"

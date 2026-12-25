#!/usr/bin/env bash
set -euo pipefail

# ------------------------------ User settings ------------------------------
PROFILE="dog"
CONFIG_PATH="../vision/configs/runtime.yaml"
MODEL_PATH="../vision/weights/best.pt"
OUTPUT_PATH="output/orin_rgbd_live_follow"
ORIN_HOST="192.168.123.18"
ORIN_PORT="5601"
COMMAND_HOST="127.0.0.1"
COMMAND_PORT="5602"
MOTION_MODE="follow"
TARGET_CLASS="yellow_cube"
RGBD_TIMEOUT="5.0"
PERCEPTION_TIMEOUT="1.0"
MAX_FORWARD="0.10"
MAX_LATERAL="0.00"
MAX_YAW_RATE="0.35"
SAVE_EVERY="10"
CAMERA_HEIGHT="0.399"
CAMERA_PITCH_DOWN_DEG="40.34"
# ---------------------------------------------------------------------------

if [[ "${1:-}" != "--execute" ]]; then
  echo "Refusing live motion. Re-run with the exact --execute argument." >&2
  exit 2
fi
shift
EXTRA_ARGS=()
while (( $# > 0 )); do
  case "$1" in
    --target-class)
      [[ $# -ge 2 ]] || { echo "Missing value for --target-class" >&2; exit 2; }
      TARGET_CLASS="$2"
      shift 2
      ;;
    --rgbd-host)
      [[ $# -ge 2 ]] || { echo "Missing value for --rgbd-host" >&2; exit 2; }
      ORIN_HOST="$2"
      shift 2
      ;;
    --headless)
      EXTRA_ARGS+=(--headless)
      shift
      ;;
    *)
      echo "Usage: $0 --execute [--target-class yellow_cube|zucchini|bowl] [--rgbd-host HOST] [--headless]" >&2
      exit 2
      ;;
  esac
done
if [[ ! "$TARGET_CLASS" =~ ^(yellow_cube|zucchini|bowl)$ ]]; then
  echo "Usage: $0 --execute [--target-class yellow_cube|zucchini|bowl] [--rgbd-host HOST] [--headless]" >&2
  exit 2
fi

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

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
  --camera-height "$CAMERA_HEIGHT" \
  --camera-pitch-down-deg "$CAMERA_PITCH_DOWN_DEG" \
  --save-every "$SAVE_EVERY" \
  --command-udp-host "$COMMAND_HOST" \
  --command-udp-port "$COMMAND_PORT" \
  --motion-mode "$MOTION_MODE" \
  --target-class "$TARGET_CLASS" \
  --continuous-follow \
  --enable-motion-output \
  "${EXTRA_ARGS[@]}"

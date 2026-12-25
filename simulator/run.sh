#!/usr/bin/env bash
set -euo pipefail

# ------------------------------ User settings ------------------------------
TASK_NAME="unitree_go2_random_mlp"
ROBOT_LAB_CONFIG="../locomotion/run/train_go2_mlp.yaml"
CHECKPOINT_PATH="model_39999.pt"
VISION_CONFIG="../vision/configs/runtime.yaml"
VISION_MODEL="../vision/weights/best.pt"
CUDA_DEVICES="0"
SEED="42"
TRASH_COUNT="9"
MAX_STEPS="1200"
WARMUP_STEPS="10"
PERCEPTION_EVERY="5"
VIDEO_LENGTH="1200"
OUTPUT_DIR="output/continuous_demo"
HEADLESS="true"
RECORD_VIDEO="true"
# ---------------------------------------------------------------------------

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

export CUDA_VISIBLE_DEVICES="$CUDA_DEVICES"

RUN_ARGS=(
    --task="$TASK_NAME"
    --robot-lab-config="$ROBOT_LAB_CONFIG"
    --checkpoint="$CHECKPOINT_PATH"
    --vision-config="$VISION_CONFIG"
    --vision-model="$VISION_MODEL"
    --seed="$SEED"
    --trash-count="$TRASH_COUNT"
    --max-steps="$MAX_STEPS"
    --warmup-steps="$WARMUP_STEPS"
    --perception-every="$PERCEPTION_EVERY"
    --video-length="$VIDEO_LENGTH"
    --output-dir="$OUTPUT_DIR"
    --enable_cameras
)

if [[ "$HEADLESS" == "true" ]]; then
    RUN_ARGS+=(--headless)
fi
if [[ "$RECORD_VIDEO" == "true" ]]; then
    RUN_ARGS+=(--video)
fi
exec python run_simulator.py "${RUN_ARGS[@]}"

#!/usr/bin/env bash
set -euo pipefail

# ------------------------------ User settings ------------------------------
TASK_NAME="unitree_go2_random_mlp"
CONFIG_PATH="config.yaml"
CUDA_DEVICES="1"
CHECKPOINT_PATH=""                         # Empty: use CONFIG_PATH/latest run.
NUM_ENVS=""                                # Empty: use CONFIG_PATH.
VIDEO_LENGTH=""                            # Empty: use CONFIG_PATH.
# ---------------------------------------------------------------------------

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

export ROBOT_LAB_CONFIG="$CONFIG_PATH"
export CUDA_VISIBLE_DEVICES="$CUDA_DEVICES"

PLAY_ARGS=(--task="$TASK_NAME" --headless --enable_cameras)
if [[ -n "$CHECKPOINT_PATH" ]]; then
    PLAY_ARGS+=(--checkpoint="$CHECKPOINT_PATH")
fi
if [[ -n "$NUM_ENVS" ]]; then
    PLAY_ARGS+=(--num_envs="$NUM_ENVS")
fi
if [[ -n "$VIDEO_LENGTH" ]]; then
    PLAY_ARGS+=(--video_length="$VIDEO_LENGTH")
fi

python scripts/reinforcement_learning/rsl_rl/play.py \
    "${PLAY_ARGS[@]}"

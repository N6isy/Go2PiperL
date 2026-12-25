#!/usr/bin/env bash
set -euo pipefail

# ------------------------------ User settings ------------------------------
TASK_NAME="unitree_go2_random_mlp"
CONFIG_PATH="config.yaml"
CUDA_DEVICES="2,3,4,5,6,7"
NNODES="1"
NPROC_PER_NODE="6"
MASTER_PORT="29500"
NUM_ENVS=""                               # Empty: use CONFIG_PATH.
MAX_ITERATIONS=""                         # Empty: use CONFIG_PATH.
# ---------------------------------------------------------------------------

# Allow the launchers under run/ to reuse this script without environment
# variable overrides. Normal use only requires editing the settings above.
for arg in "$@"; do
    case "$arg" in
        --task-name=*) TASK_NAME="${arg#*=}" ;;
        --config-path=*) CONFIG_PATH="${arg#*=}" ;;
        --cuda-devices=*) CUDA_DEVICES="${arg#*=}" ;;
        --nnodes=*) NNODES="${arg#*=}" ;;
        --nproc-per-node=*) NPROC_PER_NODE="${arg#*=}" ;;
        --master-port=*) MASTER_PORT="${arg#*=}" ;;
        --num-envs=*) NUM_ENVS="${arg#*=}" ;;
        --max-iterations=*) MAX_ITERATIONS="${arg#*=}" ;;
        *)
            echo "Unknown argument: $arg" >&2
            exit 2
            ;;
    esac
done

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

export ROBOT_LAB_CONFIG="$CONFIG_PATH"
export CUDA_VISIBLE_DEVICES="$CUDA_DEVICES"

TRAIN_ARGS=(--task="$TASK_NAME" --headless --distributed)
if [[ -n "$NUM_ENVS" ]]; then
    TRAIN_ARGS+=(--num_envs="$NUM_ENVS")
fi
if [[ -n "$MAX_ITERATIONS" ]]; then
    TRAIN_ARGS+=(--max_iterations="$MAX_ITERATIONS")
fi

python -m torch.distributed.run \
    --nnodes="$NNODES" \
    --nproc_per_node="$NPROC_PER_NODE" \
    --master_port="$MASTER_PORT" \
    scripts/reinforcement_learning/rsl_rl/train.py \
    "${TRAIN_ARGS[@]}"

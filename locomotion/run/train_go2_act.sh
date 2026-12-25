#!/usr/bin/env bash
set -euo pipefail

# ------------------------------ User settings ------------------------------
TASK_NAME="unitree_go2_random_act"
CONFIG_FILE="train_go2_act.yaml"
CUDA_DEVICES="2,3,4,5,6,7"
NNODES="1"
NPROC_PER_NODE="6"
MASTER_PORT="29500"
NUM_ENVS=""                               # Empty: use CONFIG_FILE.
MAX_ITERATIONS=""                         # Empty: use CONFIG_FILE.
# ---------------------------------------------------------------------------

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LOCOMOTION_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"

exec "$LOCOMOTION_DIR/train.sh" \
    --task-name="$TASK_NAME" \
    --config-path="$SCRIPT_DIR/$CONFIG_FILE" \
    --cuda-devices="$CUDA_DEVICES" \
    --nnodes="$NNODES" \
    --nproc-per-node="$NPROC_PER_NODE" \
    --master-port="$MASTER_PORT" \
    --num-envs="$NUM_ENVS" \
    --max-iterations="$MAX_ITERATIONS"

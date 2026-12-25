#!/usr/bin/env bash
set -euo pipefail

# ------------------------------ User settings ------------------------------
TASK_NAME="unitree_go2_random_mlp"
ROBOT_LAB_CONFIG="../locomotion/run/train_go2_mlp.yaml"
CHECKPOINT_PATH="model_39999.pt"
CUDA_DEVICES="0"
SEEDS=(42 123 2026)
COMMAND_TIMEOUT="0.50"
NAVIGATION_HZ="10.0"
OUTPUT_DIR="output/nav_locomotion_benchmark"
HEADLESS="true"
SAVE_STEP_LOG="true"
# ---------------------------------------------------------------------------

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

export CUDA_VISIBLE_DEVICES="$CUDA_DEVICES"
RUN_DIR="$OUTPUT_DIR/run_$(date +%Y%m%d_%H%M%S)"

ARGS=(
  --task "$TASK_NAME"
  --robot-lab-config "$ROBOT_LAB_CONFIG"
  --checkpoint "$CHECKPOINT_PATH"
  --output-dir "$RUN_DIR"
  --seeds "${SEEDS[@]}"
  --command-timeout "$COMMAND_TIMEOUT"
  --navigation-hz "$NAVIGATION_HZ"
)

if [[ "$HEADLESS" == "true" ]]; then
  ARGS+=(--headless)
fi
if [[ "$SAVE_STEP_LOG" == "true" ]]; then
  ARGS+=(--save-step-log)
fi

RUNNER_STATUS=0
python run_navigation_locomotion_benchmark.py "${ARGS[@]}" || RUNNER_STATUS=$?
if (( RUNNER_STATUS != 0 )); then
  echo "[BENCH] Runner crashed with status $RUNNER_STATUS; partial output: $RUN_DIR" >&2
  exit "$RUNNER_STATUS"
fi
if [[ ! -f "$RUN_DIR/summary.json" ]]; then
  echo "[BENCH] Missing summary.json: $RUN_DIR" >&2
  exit 2
fi
if rg -q '"status": "complete"' "$RUN_DIR/summary.json" && \
   rg -q '"passed": true' "$RUN_DIR/summary.json"; then
  echo "[BENCH] Final verdict: PASS ($RUN_DIR)"
  exit 0
fi
echo "[BENCH] Final verdict: FAIL ($RUN_DIR)" >&2
exit 1

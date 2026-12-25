#!/usr/bin/env bash
set -euo pipefail

# ------------------------------ User settings ------------------------------
PYTHON_EXECUTABLE="python"
PROFILE="dog"
# ---------------------------------------------------------------------------

if [[ $# -gt 1 ]]; then
  echo "Usage: $0 [dog|arm]" >&2
  exit 2
fi
if [[ $# -eq 1 ]]; then
  PROFILE="$1"
fi
if [[ "$PROFILE" != "dog" && "$PROFILE" != "arm" ]]; then
  echo "Unknown profile: $PROFILE (expected dog or arm)" >&2
  exit 2
fi

ROOT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
export YOLO_CONFIG_DIR="$ROOT_DIR/.runtime_cache/ultralytics"
cd "$ROOT_DIR"
exec "$PYTHON_EXECUTABLE" -m perception_runtime.app \
  --config "$ROOT_DIR/configs/runtime.yaml" \
  --profile "$PROFILE" \
  --view split \
  --output "$ROOT_DIR/captures"

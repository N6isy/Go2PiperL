#!/usr/bin/env bash
set -euo pipefail
VISION_PYTHON="/opt/conda/envs/trash_collection/bin/python"
CONTAINER_NAME="piper-l-runtime-20261117"
VISION_OMP_THREADS="${VISION_OMP_THREADS:-3}"
VISION_MKL_THREADS="${VISION_MKL_THREADS:-3}"
VISION_OPENBLAS_THREADS="${VISION_OPENBLAS_THREADS:-1}"

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
RELEASE_DIR="$(cd -- "$SCRIPT_DIR/../../../.." && pwd)"
CAMERA_BINDING="$RELEASE_DIR/camera-python-2.50"
compgen -G "$CAMERA_BINDING/pyrealsense2*.so" >/dev/null || {
  echo 'D1 RealSense2.50 Python binding missing; no version fallback' >&2
  exit 2
}

REMOTE_VISION_URL="${PIPER_REMOTE_VISION_URL:-http://127.0.0.1:18870}"
NEW_PYTHONPATH="$CAMERA_BINDING${PYTHONPATH:+:$PYTHONPATH}"

if [ -x "$VISION_PYTHON" ]; then
  export OMP_NUM_THREADS="$VISION_OMP_THREADS"
  export MKL_NUM_THREADS="$VISION_MKL_THREADS"
  export OPENBLAS_NUM_THREADS="$VISION_OPENBLAS_THREADS"
  export PIPER_REMOTE_VISION_URL="$REMOTE_VISION_URL"
  export PYTHONPATH="$NEW_PYTHONPATH"
  exec "$VISION_PYTHON" "$@"
fi

TTY_FLAG=()
if [ -t 0 ] && [ -t 1 ]; then
  TTY_FLAG=(-it)
fi

exec docker exec "${TTY_FLAG[@]}" \
  -e "OMP_NUM_THREADS=$VISION_OMP_THREADS" \
  -e "MKL_NUM_THREADS=$VISION_MKL_THREADS" \
  -e "OPENBLAS_NUM_THREADS=$VISION_OPENBLAS_THREADS" \
  -e "PIPER_REMOTE_VISION_URL=$REMOTE_VISION_URL" \
  -e "PYTHONPATH=$NEW_PYTHONPATH" \
  "$CONTAINER_NAME" "$VISION_PYTHON" "$@"

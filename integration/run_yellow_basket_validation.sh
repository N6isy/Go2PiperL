#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
cd "$SCRIPT_DIR"
export PYTHONPATH="$PROJECT_ROOT:$SCRIPT_DIR${PYTHONPATH:+:$PYTHONPATH}"

if ! python -c 'import cv2, numpy' >/dev/null 2>&1; then
  echo "The current Python environment needs OpenCV and NumPy." >&2
  echo "Activate the same environment used by run_rgbd_validation.sh." >&2
  exit 2
fi

exec python validate_yellow_basket_rgbd.py "$@"

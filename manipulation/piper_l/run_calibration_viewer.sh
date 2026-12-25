#!/usr/bin/env bash
set -euo pipefail
# ---- User-editable preview settings ----
CAMERA_SERIAL="233622079350"
HTTP_PORT="8766"
# ---- Activate the existing vision Python environment before running ----
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
exec python "$SCRIPT_DIR/tools/run_calibration_viewer.py" --serial "$CAMERA_SERIAL" --port "$HTTP_PORT"

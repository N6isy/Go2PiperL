#!/usr/bin/env bash
set -euo pipefail
# ---- User-editable camera settings ----
CAMERA_SERIAL="233622079350"
CAPTURE_FRAMES="90"
# ---- Uses Python from the caller's active environment ----
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CAPTURE_DIR="$SCRIPT_DIR/output/wrist_rgbd_$(date +%Y%m%d_%H%M%S)"
exec python "$SCRIPT_DIR/tools/capture_wrist_rgbd.py" \
  --serial "$CAMERA_SERIAL" --frames "$CAPTURE_FRAMES" --infer --output "$CAPTURE_DIR"

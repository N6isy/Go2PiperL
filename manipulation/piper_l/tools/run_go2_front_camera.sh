#!/usr/bin/env bash
set -euo pipefail
# ---- Explicit camera settings; existing board binary is reused ----
PORT="5601"
WIDTH="640"
HEIGHT="480"
CAPTURE_FPS="15"
SEND_EVERY="3"
JPEG_QUALITY="90"
FRONT_CAMERA_SERIAL="243222071711"
# ---- Release-local artifact and library, copied from the existing board ----
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ARTIFACT_DIR="$SCRIPT_DIR/../vendor/go2_front_camera"
[[ -x "$ARTIFACT_DIR/go2_orin_rgbd_streamer" ]] || { echo 'Deployed front camera artifact missing' >&2; exit 2; }
export LD_LIBRARY_PATH="$ARTIFACT_DIR/lib"
exec "$ARTIFACT_DIR/go2_orin_rgbd_streamer" --port "$PORT" --width "$WIDTH" --height "$HEIGHT" \
  --fps "$CAPTURE_FPS" --send-every "$SEND_EVERY" --color-format jpeg --jpeg-quality "$JPEG_QUALITY" \
  --serial "$FRONT_CAMERA_SERIAL"

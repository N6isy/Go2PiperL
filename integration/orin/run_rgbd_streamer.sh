#!/usr/bin/env bash
set -euo pipefail

# Run on the Go2 Orin. Stop every v4l2src/realsense process first.
# ------------------------------ User settings ------------------------------
PORT="5601"
WIDTH="640"
HEIGHT="480"
CAPTURE_FPS="15"
# USB captures at 15 FPS; TCP sends every third frame, i.e. about 5 FPS.
SEND_EVERY="3"
COLOR_FORMAT="jpeg"
JPEG_QUALITY="90"
WRIST_CAMERA_SERIAL="233622079350"
ROS_PREFIX="/opt/ros/noetic"
# ---------------------------------------------------------------------------

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

if [[ ! -x ./go2_orin_rgbd_streamer ]]; then
  echo "Error: ./go2_orin_rgbd_streamer is missing; run ./build_rgbd_streamer.sh first." >&2
  exit 2
fi

export LD_LIBRARY_PATH="$ROS_PREFIX/lib:$ROS_PREFIX/lib/aarch64-linux-gnu"

exec ./go2_orin_rgbd_streamer \
  --port "$PORT" \
  --width "$WIDTH" \
  --height "$HEIGHT" \
  --fps "$CAPTURE_FPS" \
  --send-every "$SEND_EVERY" \
  --color-format "$COLOR_FORMAT" --jpeg-quality "$JPEG_QUALITY" \
  --exclude-serial "$WRIST_CAMERA_SERIAL"

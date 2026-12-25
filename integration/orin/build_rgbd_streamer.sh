#!/usr/bin/env bash
set -euo pipefail

# Run on the Go2 Orin after copying this directory there.
# ------------------------------ User settings ------------------------------
ROS_PREFIX="/opt/ros/noetic"
OUTPUT_BINARY="go2_orin_rgbd_streamer"
# ---------------------------------------------------------------------------

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

exec g++ \
  -std=c++17 \
  -O2 \
  -Wall \
  -Wextra \
  go2_orin_rgbd_streamer.cpp \
  -I"$ROS_PREFIX/include" \
  -L"$ROS_PREFIX/lib/aarch64-linux-gnu" \
  -Wl,-rpath,"$ROS_PREFIX/lib/aarch64-linux-gnu" \
  -lrealsense2 \
  -ljpeg \
  -o "$OUTPUT_BINARY"

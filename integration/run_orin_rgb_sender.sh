#!/usr/bin/env bash
set -euo pipefail

# Run this script on the Go2 Orin computer.
# ------------------------------ User settings ------------------------------
CAMERA_DEVICE="/dev/video4"
LAPTOP_IP="192.168.123.110"
DESTINATION_PORT="5600"
WIDTH="640"
HEIGHT="480"
FPS="15"
JPEG_QUALITY="65"
# ---------------------------------------------------------------------------

if [[ ! -e "$CAMERA_DEVICE" ]]; then
  echo "Error: camera node does not exist: $CAMERA_DEVICE" >&2
  exit 2
fi

exec gst-launch-1.0 -v \
  v4l2src device="$CAMERA_DEVICE" do-timestamp=true ! \
  "video/x-raw,format=YUY2,width=$WIDTH,height=$HEIGHT,framerate=$FPS/1" ! \
  videoconvert ! jpegenc quality="$JPEG_QUALITY" ! \
  rtpjpegpay pt=26 ! \
  udpsink host="$LAPTOP_IP" port="$DESTINATION_PORT" sync=false async=false

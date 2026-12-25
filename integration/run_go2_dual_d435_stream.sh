#!/usr/bin/env bash
set -euo pipefail

# User-editable deployment settings.
DESTINATION_IP="192.168.123.110"
FRONT_CAMERA_DEVICE="/dev/video4"
WRIST_CAMERA_DEVICE="/dev/video10"
FRONT_CAMERA_PORT="5604"
WRIST_CAMERA_PORT="5610"
WIDTH="640"
HEIGHT="480"
FPS="6"
JPEG_QUALITY="80"

for device in "${FRONT_CAMERA_DEVICE}" "${WRIST_CAMERA_DEVICE}"; do
  [[ -e "${device}" ]] || {
    printf 'Camera device is missing: %s\n' "${device}" >&2
    exit 2
  }
done

cleanup() {
  local status=$?
  trap - EXIT INT TERM
  kill "${camera_a_pid:-}" "${camera_b_pid:-}" 2>/dev/null || true
  wait "${camera_a_pid:-}" "${camera_b_pid:-}" 2>/dev/null || true
  exit "${status}"
}
trap cleanup EXIT INT TERM

stream_camera() {
  local device=$1
  local port=$2
  gst-launch-1.0 -q -e \
    v4l2src device="${device}" do-timestamp=true ! \
    "video/x-raw,format=YUY2,width=${WIDTH},height=${HEIGHT},framerate=${FPS}/1" ! \
    videoconvert ! jpegenc quality="${JPEG_QUALITY}" ! \
    rtpjpegpay pt=26 ! \
    udpsink host="${DESTINATION_IP}" port="${port}" sync=false async=false
}

printf 'Streaming FRONT %s -> %s:%s\n' "${FRONT_CAMERA_DEVICE}" "${DESTINATION_IP}" "${FRONT_CAMERA_PORT}"
printf 'Streaming WRIST %s -> %s:%s\n' "${WRIST_CAMERA_DEVICE}" "${DESTINATION_IP}" "${WRIST_CAMERA_PORT}"
printf 'Press Ctrl+C to stop both streams.\n'

stream_camera "${FRONT_CAMERA_DEVICE}" "${FRONT_CAMERA_PORT}" &
camera_a_pid=$!
stream_camera "${WRIST_CAMERA_DEVICE}" "${WRIST_CAMERA_PORT}" &
camera_b_pid=$!

wait -n "${camera_a_pid}" "${camera_b_pid}"
printf 'One camera stream exited; stopping both streams.\n' >&2
exit 1

#!/usr/bin/env bash
set -euo pipefail

# These ports must match run_go2_dual_d435_stream.sh on the Go2.
FRONT_CAMERA_PORT="5604"
WRIST_CAMERA_PORT="5610"
WIDTH="640"
HEIGHT="480"
JITTER_LATENCY_MS="120"

printf 'Opening the Go2 dual-camera viewer. Close the window or press Ctrl+C to stop.\n'

gst-launch-1.0 -q -e \
  compositor name=mix background=black \
    sink_0::xpos=0 sink_0::ypos=0 \
    sink_1::xpos="${WIDTH}" sink_1::ypos=0 ! \
  "video/x-raw,width=$((WIDTH * 2)),height=${HEIGHT}" ! \
  videoconvert ! autovideosink sync=false \
  udpsrc port="${FRONT_CAMERA_PORT}" \
    caps="application/x-rtp,media=video,encoding-name=JPEG,payload=26,clock-rate=90000" ! \
    rtpjitterbuffer latency="${JITTER_LATENCY_MS}" drop-on-latency=true ! \
    rtpjpegdepay ! jpegdec ! videoconvert ! \
    textoverlay text="FRONT CAMERA  /dev/video4" valignment=top halignment=left \
      shaded-background=true ! queue ! mix.sink_0 \
  udpsrc port="${WRIST_CAMERA_PORT}" \
    caps="application/x-rtp,media=video,encoding-name=JPEG,payload=26,clock-rate=90000" ! \
    rtpjitterbuffer latency="${JITTER_LATENCY_MS}" drop-on-latency=true ! \
    rtpjpegdepay ! jpegdec ! videoconvert ! \
    textoverlay text="WRIST CAMERA  /dev/video10" valignment=top halignment=left \
      shaded-background=true ! queue ! mix.sink_1

#!/usr/bin/env bash
set -euo pipefail
# ---- User-editable recording settings ----
ROS_SETUP="/opt/ros/humble/setup.bash"
SDK_SITE="/home/liuzeqi/.venvs/piper-l-readonly/lib/python3.10/site-packages"
ROS_DOMAIN="52"
# ---- Feedback-only capture: no control node callbacks ----
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
set +u
source "$ROS_SETUP"
source "$SCRIPT_DIR/ros_ws/install/setup.bash"
set -u
export ROS_DOMAIN_ID="$ROS_DOMAIN" ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE
export PYTHONPATH="$SDK_SITE${PYTHONPATH:+:$PYTHONPATH}"
export ROS_LOG_DIR="$SCRIPT_DIR/output/ros_calibration_logs"
exec /usr/bin/python3 "$SCRIPT_DIR/tools/capture_ros_inputs.py" \
  --output "$SCRIPT_DIR/output/calibration_capture_$(date +%Y%m%d_%H%M%S)"

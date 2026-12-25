#!/usr/bin/env bash
set -euo pipefail
# ---- User-editable observation settings ----
ROS_SETUP="/opt/ros/humble/setup.bash"
SDK_SITE="/home/liuzeqi/.venvs/piper-l-readonly/lib/python3.10/site-packages"
ROS_DOMAIN="52"
OBSERVATION_SECONDS="15"
# ---- Internal launch ----
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
set +u
source "$ROS_SETUP"
source "$SCRIPT_DIR/ros_ws/install/setup.bash"
set -u
export ROS_DOMAIN_ID="$ROS_DOMAIN" ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE
export PYTHONPATH="$SDK_SITE${PYTHONPATH:+:$PYTHONPATH}"
export ROS_LOG_DIR="$SCRIPT_DIR/output/ros_observer_logs"
exec /usr/bin/python3 "$SCRIPT_DIR/tools/run_ros_observer.py" \
  --seconds "$OBSERVATION_SECONDS" --output "$SCRIPT_DIR/output/ros_observer_$(date +%Y%m%d_%H%M%S).jsonl"

#!/usr/bin/env bash
set -euo pipefail
# ---- User-editable settings: visualization only, not live robot domain ----
OFFLINE_ROS_DOMAIN="51"
ROS_SETUP="/opt/ros/humble/setup.bash"
# ---- Starts isolated planner/RViz/synthetic playback, never a CAN driver ----
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
set +u
source "$ROS_SETUP"
set -u
export ROS_DOMAIN_ID="$OFFLINE_ROS_DOMAIN" ROS_LOCALHOST_ONLY=1
unset CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE
export PYTHONPATH="$SCRIPT_DIR${PYTHONPATH:+:$PYTHONPATH}"
exec ros2 launch "$SCRIPT_DIR/offline_moveit.launch.py" visualize:=true

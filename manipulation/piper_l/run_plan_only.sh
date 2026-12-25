#!/usr/bin/env bash
set -euo pipefail
# ---- User-editable settings ----
OFFLINE_ROS_DOMAIN="51"
ROS_SETUP="/opt/ros/humble/setup.bash"
# ---- Internal paths: request must go only to isolated offline MoveIt ----
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
set +u
source "$ROS_SETUP"
set -u
export ROS_DOMAIN_ID="$OFFLINE_ROS_DOMAIN" ROS_LOCALHOST_ONLY=1
unset CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE
export PYTHONPATH="$SCRIPT_DIR${PYTHONPATH:+:$PYTHONPATH}"
if [[ $# -eq 0 ]]; then
  set -- --request "$SCRIPT_DIR/examples/moveit_request.json"
fi
exec python3 -m piper_l_task.cli moveit-plan "$@"

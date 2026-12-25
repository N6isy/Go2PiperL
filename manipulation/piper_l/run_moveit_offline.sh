#!/usr/bin/env bash
set -euo pipefail
# ---- User-editable settings (reserved offline domain, never Go2 domain 0) ----
OFFLINE_ROS_DOMAIN="51"
ROS_SETUP="/opt/ros/humble/setup.bash"
# ---- Internal launch: NO hardware driver or trajectory executor ----
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
set +u
source "$ROS_SETUP"
set -u
export ROS_DOMAIN_ID="$OFFLINE_ROS_DOMAIN"
export ROS_LOCALHOST_ONLY=1
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE
export PYTHONPATH="$SCRIPT_DIR${PYTHONPATH:+:$PYTHONPATH}"
if [[ -n "${PIPER_OFFLINE_MOVEIT_DIR:-}" && " $* " != *" visualize:=true "* ]]; then
  exec /usr/bin/python3 "$SCRIPT_DIR/piper_l_task/offline_moveit_daemon.py" hold "$@"
fi
exec ros2 launch "$SCRIPT_DIR/offline_moveit.launch.py" "$@"

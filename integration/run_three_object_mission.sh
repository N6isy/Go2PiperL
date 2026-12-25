#!/usr/bin/env bash
set -euo pipefail
# ------------------------------ User settings ------------------------------
GO2_SETUP="/home/liuzeqi/EAI/go2/go2_ros2_nav/setup_go2_nav.sh"
NET_IFACE="wlp4s0"
ROS_DOMAIN="0"
BOARD_HOST="lzq@192.168.123.18"
BOARD_MANAGER="/home/lzq/Project/Go2_Codebase/integration/manage_go2_board_services.sh"
# ---------------------------------------------------------------------------
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [[ $# -lt 3 || "$1" != "--execute" || "$2" != "--confirm" || "$3" != "SUPERVISED_THREE_OBJECT_MISSION" ]]; then
  echo "Usage: $0 --execute --confirm SUPERVISED_THREE_OBJECT_MISSION" >&2
  echo "Real movement: three different classes, pick/empty fallback, return/drop, stop at basket." >&2
  exit 2
fi
export UNITREE_NET_IFACE="$NET_IFACE" ROS_DOMAIN_ID="$ROS_DOMAIN"
# Hold the lock through exec and child cleanup; never run two mission owners.
exec 9>"$SCRIPT_DIR/.three_object_mission.lock"
if ! flock -n 9; then
  echo "Another three-object mission is still running or cleaning up; no task started." >&2
  exit 2
fi
set +u
source "$GO2_SETUP"
set -u
exec /usr/bin/python3 "$SCRIPT_DIR/three_object_mission.py" "$@" \
  --board-host "$BOARD_HOST" --board-manager "$BOARD_MANAGER"

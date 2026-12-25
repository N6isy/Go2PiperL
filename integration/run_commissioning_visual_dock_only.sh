#!/usr/bin/env bash
set -euo pipefail

# Attended, empty-gripper visual docking from an operator-verified pre-dock.
# No Nav2 or D1 motion is started by this script.
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
GO2_SETUP=/home/liuzeqi/EAI/go2/go2_ros2_nav/setup_go2_nav.sh

if [[ $# -lt 3 || $# -gt 4 || "${1:-}" != --execute || "${2:-}" != --confirm || \
      "${3:-}" != GO2_STANDING_NO_PAYLOAD || \
      ( $# -eq 4 && "${4:-}" != --map-staging-edge-reacquire ) ]]; then
  echo "Usage: $0 --execute --confirm GO2_STANDING_NO_PAYLOAD [--map-staging-edge-reacquire]" >&2
  exit 2
fi
edge_args=()
if [[ "${4:-}" == --map-staging-edge-reacquire ]]; then
  edge_args+=(--map-staging-edge-reacquire --stop-depth 0.35 --stop-bearing 5.0)
fi

export UNITREE_NET_IFACE=wlp4s0 ROS_DOMAIN_ID=0
set +u
source "$GO2_SETUP"
set -u
cd "$SCRIPT_DIR"

if ss -H -lun 2>/dev/null | grep -qE '(^|[[:space:]])127\.0\.0\.1:5602([[:space:]]|$)'; then
  echo "Visual Sport gateway is running on UDP 5602; refusing mixed control." >&2
  exit 3
fi
if ! active_actions="$(timeout 8 ros2 action list 2>&1)"; then
  echo "Cannot verify that Nav2 is stopped: $active_actions" >&2
  exit 3
fi
if grep -q '^/navigate_to_pose$' <<<"$active_actions"; then
  echo "Nav2 NavigateToPose is available; stop the return navigation stack first." >&2
  exit 3
fi

avoidance_lease=false
cleaning=false
cleanup() {
  local status=$?
  [[ "$cleaning" == false ]] || exit "$status"
  cleaning=true
  trap - EXIT INT TERM
  if [[ "$avoidance_lease" == true ]]; then
    if ! /usr/bin/python3 "$SCRIPT_DIR/manage_return_obstacle_avoidance.py" \
        stop-and-restore --confirm RESTORE_AVOIDANCE_AND_STOP; then
      echo "CRITICAL: StopMove/avoidance restoration not verified; do not move Go2." >&2
      status=5
    fi
  fi
  exit "$status"
}
trap cleanup EXIT INT TERM

/usr/bin/python3 "$SCRIPT_DIR/check_return_localization.py"
/usr/bin/python3 "$SCRIPT_DIR/manage_return_obstacle_avoidance.py" \
  assert-on --confirm ATTENDED_RETURN_PREFLIGHT
avoidance_lease=true  # A setter timeout may hide a change already applied.
/usr/bin/python3 "$SCRIPT_DIR/manage_return_obstacle_avoidance.py" \
  disable --confirm ATTENDED_RETURN_AVOIDANCE_OFF

"$SCRIPT_DIR/run_autonomous_basket_docking.sh" \
  --execute --confirm AUTONOMOUS_BASKET_DOCK "${edge_args[@]}" --max-runtime 0

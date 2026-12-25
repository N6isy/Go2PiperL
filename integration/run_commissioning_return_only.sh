#!/usr/bin/env bash
set -euo pipefail

# Resume map return from a standing Go2 after the previous visual/Sport gateway
# has stopped. Held-payload mode requires D1 carry status throughout return.
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# ------------------------------ User settings ------------------------------
GO2_SETUP="/home/liuzeqi/EAI/go2/go2_ros2_nav/setup_go2_nav.sh"
RL_MODE=false
if [[ "${GO2_MOTION_BACKEND:-sport}" == "rl" || "${GO2_MOTION_BACKEND:-sport}" == "RL" ]]; then
  RL_MODE=true
fi
if [[ "$RL_MODE" == true ]]; then
  NAV_LINEAR_SPEED="${GO2_RL_NAV_LINEAR_SPEED:-0.26}"
  NAV_ANGULAR_SPEED="${GO2_RL_NAV_ANGULAR_SPEED:-0.38}"
else
  NAV_LINEAR_SPEED="0.14"
  NAV_ANGULAR_SPEED="0.22"
fi
BASKET_STOP_DEPTH="0.30"
BASKET_FINAL_ADVANCE="0.10"
BASKET_GOAL_XY_TOLERANCE="0.18"
BOARD_HOST="${GO2_BOARD_HOST:-lzq@192.168.123.117}"
RGBD_HOST="${GO2_RGBD_HOST:-192.168.123.117}"
export GO2_RGBD_HOST="$RGBD_HOST"
BOARD_MANAGER="${GO2_BOARD_MANAGER:-/home/lzq/Project/Go2_Codebase/integration/manage_go2_board_services.sh}"
PIPER_RUN_GO2="$SCRIPT_DIR/../manipulation/piper_l/run_go2.sh"
CYCLONEDDS_WIRELESS_XML="$SCRIPT_DIR/config/cyclonedds_wireless.xml"
TASK_DASHBOARD="${GO2_ENABLE_DASHBOARD:-true}"
TASK_RGBD_RELAY="127.0.0.1:5606"
WRIST_MJPEG_URL="http://127.0.0.1:18866/stream.mjpg"
CYCLONEDDS_LOCAL_XML="$SCRIPT_DIR/config/cyclonedds_local_lo.xml"
if [[ "$RL_MODE" == true ]]; then
  export ROS_NET_IFACE="lo"
  export ROS_DOMAIN_VAL="${GO2_RL_LOCAL_DOMAIN_ID:-10}"
  export ROS_CYCLONE_URI="file://$CYCLONEDDS_LOCAL_XML"
  export UNITREE_NET_IFACE="$ROS_NET_IFACE"
  export ROS_DOMAIN_ID="$ROS_DOMAIN_VAL"
  export CYCLONEDDS_URI="$ROS_CYCLONE_URI"
else
  export ROS_NET_IFACE="wlp4s0"
  export ROS_DOMAIN_VAL="0"
  if [[ "$RGBD_HOST" == "192.168.123.117" && -r "$CYCLONEDDS_WIRELESS_XML" ]]; then
    export ROS_CYCLONE_URI="${CYCLONEDDS_URI:-file://$CYCLONEDDS_WIRELESS_XML}"
    export CYCLONEDDS_URI="$ROS_CYCLONE_URI"
  else
    export ROS_CYCLONE_URI="${CYCLONEDDS_URI:-}"
  fi
fi
# ---------------------------------------------------------------------------
RUN_ROOT="$SCRIPT_DIR/output/commissioning_return_only/$(date +%Y%m%d_%H%M%S)"
PREALIGN_LOG="$RUN_ROOT/prealign.log"
NAVIGATION_LOG="$RUN_ROOT/navigation.log"
FACE_BASKET_LOG="$RUN_ROOT/face_basket.log"
DOCKING_LOG="$RUN_ROOT/docking.log"

if [[ "${1:-}" != "--execute" || "${2:-}" != "--confirm" || \
      ( "${3:-}" != "GO2_STANDING_NO_PAYLOAD" && \
        "${3:-}" != "GO2_STANDING_PAYLOAD_HELD" ) || \
      "${4:-}" != "--use-existing-localization" || \
      ( $# -ne 4 && \
        ( $# -ne 7 || "${5:-}" != "--supervised-loaded-candidate" || \
          "${6:-}" != "--confirm-loaded-candidate" || \
          "${7:-}" != "SUPERVISED_LOADED_CANDIDATE" ) ) ]]; then
  echo "Usage: $0 --execute --confirm GO2_STANDING_NO_PAYLOAD|GO2_STANDING_PAYLOAD_HELD --use-existing-localization [--supervised-loaded-candidate --confirm-loaded-candidate SUPERVISED_LOADED_CANDIDATE]" >&2
  exit 2
fi
payload_mode=false
[[ "$3" != "GO2_STANDING_PAYLOAD_HELD" ]] || payload_mode=true
supervised_loaded_candidate=false
[[ $# -ne 7 ]] || supervised_loaded_candidate=true
if [[ "$supervised_loaded_candidate" == true && "$payload_mode" != true ]]; then
  echo "Loaded candidate override requires GO2_STANDING_PAYLOAD_HELD." >&2
  exit 2
fi
export RETURN_PAYLOAD_MODE="$payload_mode"
export RETURN_SUPERVISED_LOADED_CANDIDATE="$supervised_loaded_candidate"
[[ -r "$GO2_SETUP" ]] || { echo "Go2 ROS setup missing: $GO2_SETUP" >&2; exit 2; }
[[ -r "$SCRIPT_DIR/install/d1_gateway_interfaces/setup.bash" ]] || {
  echo "Gateway interfaces are not built; run ./build_gateway_interfaces.sh" >&2
  exit 2
}

mkdir -p "$RUN_ROOT"
echo "Nav2 travel limits: ${NAV_LINEAR_SPEED} m/s, ${NAV_ANGULAR_SPEED} rad/s; visual docking limits unchanged."
echo "Basket map arrival tolerance: ${BASKET_GOAL_XY_TOLERANCE} m; early partial-basket visual handoff unchanged."
navigation_pid=""
avoidance_lease=false
cleaning=false

stop_group() {
  local pid=${1:-}
  [[ -n "$pid" ]] || return 0
  kill -INT -- "-$pid" 2>/dev/null || true
  for _ in $(seq 1 100); do
    kill -0 -- "-$pid" 2>/dev/null || return 0
    sleep 0.1
  done
  kill -TERM -- "-$pid" 2>/dev/null || true
}

restore_manual_mode() {
  env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_PROMPT_MODIFIER -u VIRTUAL_ENV \
    /bin/bash --noprofile --norc -c '
      set -eo pipefail
      export UNITREE_NET_IFACE="${ROS_NET_IFACE:-wlp4s0}"
      export ROS_DOMAIN_ID="${ROS_DOMAIN_VAL:-0}"
      set +u
      source "'$GO2_SETUP'"
      set -u
      export UNITREE_NET_IFACE="${ROS_NET_IFACE:-wlp4s0}" ROS_DOMAIN_ID="${ROS_DOMAIN_VAL:-0}"; [[ -z "${ROS_CYCLONE_URI:-}" ]] || export CYCLONEDDS_URI="$ROS_CYCLONE_URI"
      exec /usr/bin/python3 "'$SCRIPT_DIR'/restore_go2_manual_control.py" \
        --discovery-timeout 20.0 --confirm GO2_ATTENDED
    '
}

manage_independent_avoidance() {
  local operation=$1 confirmation=$2
  env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_PROMPT_MODIFIER -u VIRTUAL_ENV \
    /bin/bash --noprofile --norc -c '
      set -eo pipefail
      export UNITREE_NET_IFACE="${ROS_NET_IFACE:-wlp4s0}"
      export ROS_DOMAIN_ID="${ROS_DOMAIN_VAL:-0}"
      set +u
      source "'$GO2_SETUP'"
      set -u
      export UNITREE_NET_IFACE="${ROS_NET_IFACE:-wlp4s0}" ROS_DOMAIN_ID="${ROS_DOMAIN_VAL:-0}"; [[ -z "${ROS_CYCLONE_URI:-}" ]] || export CYCLONEDDS_URI="$ROS_CYCLONE_URI"
      exec /usr/bin/python3 "'$SCRIPT_DIR'/manage_return_obstacle_avoidance.py" \
        "$1" --confirm "$2"
    ' _ "$operation" "$confirmation"
}

check_nav_ready_without_motion() {
  env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_PROMPT_MODIFIER -u VIRTUAL_ENV \
    /bin/bash --noprofile --norc -c '
      set -eo pipefail
      export UNITREE_NET_IFACE="${ROS_NET_IFACE:-wlp4s0}"
      export ROS_DOMAIN_ID="${ROS_DOMAIN_VAL:-0}"
      set +u
      source "'$GO2_SETUP'"
      source "'$SCRIPT_DIR'/install/d1_gateway_interfaces/setup.bash"
      set -u
      export UNITREE_NET_IFACE="${ROS_NET_IFACE:-wlp4s0}" ROS_DOMAIN_ID="${ROS_DOMAIN_VAL:-0}"; [[ -z "${ROS_CYCLONE_URI:-}" ]] || export CYCLONEDDS_URI="$ROS_CYCLONE_URI"
      return_args=(--preflight-only --config "'$SCRIPT_DIR'/config/real_mission.local.yaml"
        --basket-arrival-tolerance "'$BASKET_GOAL_XY_TOLERANCE'")
      if [[ "${RETURN_PAYLOAD_MODE:-false}" != true ]]; then
        return_args+=(--commissioning-no-payload --commissioning-accept-candidate)
      elif [[ "${RETURN_PIPER_MODE:-false}" == true ]]; then
        return_args+=(--piper-payload-held --visual-handoff --supervised-loaded-candidate)
      elif [[ "${RETURN_SUPERVISED_LOADED_CANDIDATE:-false}" == true ]]; then
        return_args+=(--visual-handoff --supervised-loaded-candidate)
      fi
      exec /usr/bin/python3 "'$SCRIPT_DIR'/return_payload_to_drop_zone.py" "${return_args[@]}"
    '
}

cleanup() {
  local status=$?
  [[ "$cleaning" == false ]] || exit "$status"
  cleaning=true
  trap - EXIT INT TERM
  stop_group "$navigation_pid"
  [[ -z "$navigation_pid" ]] || wait "$navigation_pid" 2>/dev/null || true
  if [[ "$avoidance_lease" == true ]]; then
    if ! manage_independent_avoidance stop-and-restore RESTORE_AVOIDANCE_AND_STOP \
      | tee -a "$NAVIGATION_LOG"; then
      echo "CRITICAL: independent avoidance restoration was not verified; do not move Go2." >&2
      status=5
    fi
  fi
  if [[ "$RL_MODE" == true ]]; then
    env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_PROMPT_MODIFIER -u VIRTUAL_ENV \
      /bin/bash --noprofile --norc -c '
        export UNITREE_NET_IFACE="${ROS_NET_IFACE:-wlp4s0}" ROS_DOMAIN_ID="${ROS_DOMAIN_VAL:-0}"
        set +u; source "'"$GO2_SETUP"'"; set -u; export UNITREE_NET_IFACE="${ROS_NET_IFACE:-wlp4s0}" ROS_DOMAIN_ID="${ROS_DOMAIN_VAL:-0}"; [[ -z "${ROS_CYCLONE_URI:-}" ]] || export CYCLONEDDS_URI="$ROS_CYCLONE_URI"
        /usr/bin/python3 "'"$SCRIPT_DIR"'/rl_locomotion_bridge.py" --cli stop
      ' >>"$NAVIGATION_LOG" 2>&1 || true
  elif [[ "$avoidance_lease" == true || -n "$navigation_pid" ]]; then
    restore_manual_mode >>"$NAVIGATION_LOG" 2>&1 || true
  fi
  echo "Return-only navigation stopped; independent avoidance restoration attempted; FreeAvoid OFF was requested."
  echo "Logs: $RUN_ROOT"
  exit "$status"
}
trap cleanup EXIT INT TERM

if ss -H -lun 2>/dev/null | grep -qE '(^|[[:space:]])127\.0\.0\.1:5602([[:space:]]|$)'; then
  echo "UDP 5602 is occupied by a visual Sport gateway; refusing mixed control." >&2
  exit 3
fi

if [[ "$payload_mode" == true ]]; then
  echo "HELD-PAYLOAD RETURN CONFIRMED: standing Go2, D1 carry required, attended operation."
else
  echo "COMMISSIONING RETURN-ONLY CONFIRMED: standing Go2, no payload, attended operation."
fi
if ! env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_PROMPT_MODIFIER -u VIRTUAL_ENV \
  /bin/bash --noprofile --norc -c '
    set -eo pipefail
    export UNITREE_NET_IFACE="${ROS_NET_IFACE:-wlp4s0}"
    export ROS_DOMAIN_ID="${ROS_DOMAIN_VAL:-0}"
    set +u
    source "'$GO2_SETUP'"
    set -u
      export UNITREE_NET_IFACE="${ROS_NET_IFACE:-wlp4s0}" ROS_DOMAIN_ID="${ROS_DOMAIN_VAL:-0}"; [[ -z "${ROS_CYCLONE_URI:-}" ]] || export CYCLONEDDS_URI="$ROS_CYCLONE_URI"
    exec /usr/bin/python3 "'$SCRIPT_DIR'/piper_return_guard.py" --check-thermal --timeout 6.0
  '; then
  echo "Return refused: Go2 motor temperature is in the danger zone (>=65°C) or /lowstate is unavailable." >&2
  exit 3
fi
if [[ "${GO2_FAST_HANDOFF:-0}" != "1" ]]; then
  if ! env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_PROMPT_MODIFIER -u VIRTUAL_ENV \
    /bin/bash --noprofile --norc -c '
      set -eo pipefail
      export UNITREE_NET_IFACE="${ROS_NET_IFACE:-wlp4s0}"
      export ROS_DOMAIN_ID="${ROS_DOMAIN_VAL:-0}"
      set +u
      source "'$GO2_SETUP'"
      set -u
      export UNITREE_NET_IFACE="${ROS_NET_IFACE:-wlp4s0}" ROS_DOMAIN_ID="${ROS_DOMAIN_VAL:-0}"; [[ -z "${ROS_CYCLONE_URI:-}" ]] || export CYCLONEDDS_URI="$ROS_CYCLONE_URI"
      exec /usr/bin/python3 "'$SCRIPT_DIR'/check_return_localization.py"
    '; then
    echo "Return refused: saved-map localization is unavailable." >&2
    exit 3
  fi
fi
export RETURN_PIPER_MODE=false
if [[ "$RGBD_HOST" == "192.168.123.117" && -r "$PIPER_RUN_GO2" ]]; then
  export RETURN_PIPER_MODE=true
fi
if [[ "$payload_mode" == true && "$RETURN_PIPER_MODE" != true ]]; then
  env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_PROMPT_MODIFIER -u VIRTUAL_ENV \
    /bin/bash --noprofile --norc -c '
      set -eo pipefail
      export ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
      set +u
      source /opt/ros/humble/setup.bash
      source "'$SCRIPT_DIR'/install/d1_gateway_interfaces/setup.bash"
      set -u
      exec /usr/bin/python3 "'$SCRIPT_DIR'/d1_drop_action_worker.py" --check-only
    '
fi
# The early visual gate and the final direct-Sport docking require the same
# front RGB-D stream. Starting it is motionless; an unavailable camera must
# fail before the temporary obstacle-avoidance lease is acquired.
if [[ "$RGBD_HOST" == "192.168.123.117" && -r "$PIPER_RUN_GO2" ]]; then
  if [[ "${GO2_FAST_HANDOFF:-0}" != "1" ]]; then
    if [[ "$RL_MODE" == true ]]; then
      GO2_MOTION_BACKEND=rl bash "$PIPER_RUN_GO2" start --transport wireless
    else
      bash "$PIPER_RUN_GO2" start --transport wireless
    fi
  fi
  if [[ "$payload_mode" == true ]]; then
    /usr/bin/python3 "$SCRIPT_DIR/piper_return_guard.py" --check-piper-carry --require-payload || exit 4
  else
    /usr/bin/python3 "$SCRIPT_DIR/piper_return_guard.py" --check-piper-carry || exit 4
  fi
  if [[ "$TASK_DASHBOARD" == true ]]; then
    if [[ "${GO2_FAST_HANDOFF:-0}" == "1" ]]; then
      export GO2_TASK_RGBD_RELAY="$TASK_RGBD_RELAY" GO2_TASK_DASHBOARD=1
    else
      DASH_NET_FLAG="--wireless"
      [[ "$RL_MODE" != true ]] || DASH_NET_FLAG="--rl"
      bash "$SCRIPT_DIR/run_task_dashboard.sh" --open-once "$DASH_NET_FLAG" \
        --host "$RGBD_HOST" --board "$BOARD_HOST" --wrist-mjpeg-url "$WRIST_MJPEG_URL" || exit 7
      export GO2_TASK_RGBD_RELAY="$TASK_RGBD_RELAY" GO2_TASK_DASHBOARD=1
      if ! /usr/bin/python3 "$SCRIPT_DIR/wait_front_rgbd_ready.py" --timeout 8; then
        echo "Front RGB-D relay stale (likely after board reboot); restarting local task dashboard once..."
        bash "$SCRIPT_DIR/run_task_dashboard.sh" --stop || true
        bash "$SCRIPT_DIR/run_task_dashboard.sh" --open-once "$DASH_NET_FLAG" \
          --host "$RGBD_HOST" --board "$BOARD_HOST" --wrist-mjpeg-url "$WRIST_MJPEG_URL" || exit 7
        /usr/bin/python3 "$SCRIPT_DIR/wait_front_rgbd_ready.py" --timeout 20 || exit 7
      fi
    fi
  fi
else
  ssh -o BatchMode=yes -o ConnectTimeout=5 "$BOARD_HOST" \
    "$BOARD_MANAGER" start-camera --confirm CAMERA_ONLY
fi
DIRECT_RETURN_DONE=false
if [[ "$RL_MODE" == true && "${GO2_RL_DIRECT_RETURN:-1}" != "0" ]]; then
  echo "RL DIRECT-RETURN FAST PATH: checking straight-line map clearance for one-shot turn + straight drive + visual dock..."
  /usr/bin/python3 "$SCRIPT_DIR/dashboard_telemetry.py" --stage return || true
  set +e
  env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_PROMPT_MODIFIER -u VIRTUAL_ENV \
    PYTHONUNBUFFERED=1 /bin/bash --noprofile --norc -c '
      set -eo pipefail
      export UNITREE_NET_IFACE="${ROS_NET_IFACE:-wlp4s0}"
      export ROS_DOMAIN_ID="${ROS_DOMAIN_VAL:-0}"
      set +u
      source "'$GO2_SETUP'"
      set -u
      export UNITREE_NET_IFACE="${ROS_NET_IFACE:-wlp4s0}" ROS_DOMAIN_ID="${ROS_DOMAIN_VAL:-0}"; [[ -z "${ROS_CYCLONE_URI:-}" ]] || export CYCLONEDDS_URI="$ROS_CYCLONE_URI"
      exec /usr/bin/python3 "'$SCRIPT_DIR'/rl_chassis_actions.py" \
        --mode direct-return-basket --execute --confirm AUTONOMOUS_BASKET_DOCK \
        --host "'$RGBD_HOST'" \
        --config "'$SCRIPT_DIR'/config/real_mission.local.yaml" \
        --stop-depth "'$BASKET_STOP_DEPTH'" \
        --final-advance-m "'$BASKET_FINAL_ADVANCE'" \
        --stop-bearing 7.0 --max-runtime 85.0 --timeout 2.0
    ' >"$DOCKING_LOG" 2>&1
  direct_rc=$?
  set -e
  tail -n 25 "$DOCKING_LOG"
  if [[ $direct_rc -eq 0 ]]; then
    echo "RL DIRECT-RETURN SUCCEEDED: skipped Nav2 cold start; Go2 aligned and docked at basket."
    DIRECT_RETURN_DONE=true
  elif [[ $direct_rc -eq 20 ]]; then
    echo "RL DIRECT-RETURN FALLBACK (code=20): obstacle or map gate triggered; seamlessly falling back to Nav2 obstacle avoidance."
  else
    echo "RL DIRECT-RETURN FAILED (status $direct_rc); Go2 stopped; no drop attempted." >&2
    exit "$direct_rc"
  fi
fi

if [[ "$DIRECT_RETURN_DONE" != true ]]; then
NAV_RL_LAUNCH_FLAGS=""
if [[ "$RL_MODE" == true ]]; then
  NAV_RL_LAUNCH_FLAGS="enable_motion_bridge:=false use_rl_odom:=true controller_params_file:=$SCRIPT_DIR/config/drop_return_controller_rl.yaml"
fi
setsid env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_PROMPT_MODIFIER -u VIRTUAL_ENV \
  PYTHONUNBUFFERED=1 /bin/bash --noprofile --norc -c '
    set -eo pipefail
    export UNITREE_NET_IFACE="${ROS_NET_IFACE:-wlp4s0}"
    export ROS_DOMAIN_ID="${ROS_DOMAIN_VAL:-0}"
    set +u
    source "'$GO2_SETUP'"
    set -u
      export UNITREE_NET_IFACE="${ROS_NET_IFACE:-wlp4s0}" ROS_DOMAIN_ID="${ROS_DOMAIN_VAL:-0}"; [[ -z "${ROS_CYCLONE_URI:-}" ]] || export CYCLONEDDS_URI="$ROS_CYCLONE_URI"
    exec ros2 launch "'$SCRIPT_DIR'/return_to_drop_navigation.launch.py" \
      use_existing_localization:=true \
      goal_xy_tolerance:="'$BASKET_GOAL_XY_TOLERANCE'" \
      speed:="'$NAV_LINEAR_SPEED'" angular_speed:="'$NAV_ANGULAR_SPEED'" use_rviz:=false '$NAV_RL_LAUNCH_FLAGS'
  ' >"$NAVIGATION_LOG" 2>&1 &
navigation_pid=$!

if ! kill -0 "$navigation_pid" 2>/dev/null; then
  echo "Return navigation stack failed during startup:" >&2
  tail -n 100 "$NAVIGATION_LOG" >&2
  exit 4
fi

check_nav_ready_without_motion | tee -a "$NAVIGATION_LOG"

if [[ "$RL_MODE" != true ]]; then
  avoidance_lease=true  # Set before the setter: an RPC timeout may hide an applied change.
  manage_independent_avoidance prepare-disable ATTENDED_RETURN_AVOIDANCE_OFF | tee -a "$PREALIGN_LOG"
fi
echo "Checking initial heading toward basket before starting Nav2 (pure in-place pre-align if >40 deg; rl_mode=$RL_MODE)."
set +e
if [[ "$RL_MODE" == true ]]; then
  env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_PROMPT_MODIFIER -u VIRTUAL_ENV \
    PYTHONUNBUFFERED=1 /bin/bash --noprofile --norc -c '
      set -eo pipefail
      export UNITREE_NET_IFACE="${ROS_NET_IFACE:-wlp4s0}"
      export ROS_DOMAIN_ID="${ROS_DOMAIN_VAL:-0}"
      set +u
      source "'$GO2_SETUP'"
      set -u
      export UNITREE_NET_IFACE="${ROS_NET_IFACE:-wlp4s0}" ROS_DOMAIN_ID="${ROS_DOMAIN_VAL:-0}"; [[ -z "${ROS_CYCLONE_URI:-}" ]] || export CYCLONEDDS_URI="$ROS_CYCLONE_URI"
      exec /usr/bin/python3 "'$SCRIPT_DIR'/rl_chassis_actions.py" \
        --mode face-basket --execute --confirm FACE_BASKET_TURN \
        --skip-if-within-deg 40.0 --yaw-tolerance-deg 22.0 \
        --config "'$SCRIPT_DIR'/config/real_mission.local.yaml"
    ' >>"$PREALIGN_LOG" 2>&1
  prealign_result=$?
else
  env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_PROMPT_MODIFIER -u VIRTUAL_ENV \
    PYTHONUNBUFFERED=1 /bin/bash --noprofile --norc -c '
      set -eo pipefail
      export UNITREE_NET_IFACE="${ROS_NET_IFACE:-wlp4s0}"
      export ROS_DOMAIN_ID="${ROS_DOMAIN_VAL:-0}"
      set +u
      source "'$GO2_SETUP'"
      set -u
      export UNITREE_NET_IFACE="${ROS_NET_IFACE:-wlp4s0}" ROS_DOMAIN_ID="${ROS_DOMAIN_VAL:-0}"; [[ -z "${ROS_CYCLONE_URI:-}" ]] || export CYCLONEDDS_URI="$ROS_CYCLONE_URI"
      exec /usr/bin/python3 "'$SCRIPT_DIR'/face_basket_in_place.py" \
        --execute --confirm FACE_BASKET_TURN \
        --skip-if-within-deg 40.0 --yaw-tolerance-deg 22.0 \
        --host "'$RGBD_HOST'" \
        --config "'$SCRIPT_DIR'/config/real_mission.local.yaml"
    ' >>"$PREALIGN_LOG" 2>&1
  prealign_result=$?
fi
set -e
tail -n 15 "$PREALIGN_LOG"
if [[ $prealign_result -ne 0 ]]; then
  echo "Pre-Nav2 heading alignment failed (status $prealign_result); Go2 was stopped; Nav2 was not started." >&2
  exit "$prealign_result"
fi

set +e
env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_PROMPT_MODIFIER -u VIRTUAL_ENV \
  PYTHONUNBUFFERED=1 /bin/bash --noprofile --norc -c '
    set -eo pipefail
    export UNITREE_NET_IFACE="${ROS_NET_IFACE:-wlp4s0}"
    export ROS_DOMAIN_ID="${ROS_DOMAIN_VAL:-0}"
    set +u
    source "'$GO2_SETUP'"
    source "'$SCRIPT_DIR'/install/d1_gateway_interfaces/setup.bash"
    set -u
      export UNITREE_NET_IFACE="${ROS_NET_IFACE:-wlp4s0}" ROS_DOMAIN_ID="${ROS_DOMAIN_VAL:-0}"; [[ -z "${ROS_CYCLONE_URI:-}" ]] || export CYCLONEDDS_URI="$ROS_CYCLONE_URI"
    return_args=(--execute --visual-handoff --basket-approach-zone \
      --config "'$SCRIPT_DIR'/config/real_mission.local.yaml"
      --basket-arrival-tolerance "'$BASKET_GOAL_XY_TOLERANCE'")
    if [[ "${RETURN_PAYLOAD_MODE:-false}" != true ]]; then
      return_args+=(--commissioning-no-payload --commissioning-accept-candidate)
    elif [[ "${RETURN_PIPER_MODE:-false}" == true ]]; then
      return_args+=(--piper-payload-held --supervised-loaded-candidate)
    elif [[ "${RETURN_SUPERVISED_LOADED_CANDIDATE:-false}" == true ]]; then
      return_args+=(--supervised-loaded-candidate)
    fi
    exec /usr/bin/python3 "'$SCRIPT_DIR'/return_payload_to_drop_zone.py" "${return_args[@]}"
  '
nav_result=$?
set -e
if [[ $nav_result -ne 0 && $nav_result -ne 10 && $nav_result -ne 11 ]]; then
  echo "Return navigation failed (status $nav_result); visual docking was not armed." >&2
  exit "$nav_result"
fi

# There must never be two live Sport velocity producers. Even a successful
# NavigateToPose result is not a release or a docking certificate.
stop_group "$navigation_pid"
wait "$navigation_pid" 2>/dev/null || true
if kill -0 -- "-$navigation_pid" 2>/dev/null; then
  echo "CRITICAL: Nav2 process group is still alive; refusing a second Sport velocity publisher." >&2
  exit 5
fi
navigation_pid=""
if [[ "$RL_MODE" == true ]]; then
  env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_PROMPT_MODIFIER -u VIRTUAL_ENV \
    /bin/bash --noprofile --norc -c '
      export UNITREE_NET_IFACE="${ROS_NET_IFACE:-wlp4s0}" ROS_DOMAIN_ID="${ROS_DOMAIN_VAL:-0}"
      set +u; source "'$GO2_SETUP'"; set -u; export UNITREE_NET_IFACE="${ROS_NET_IFACE:-wlp4s0}" ROS_DOMAIN_ID="${ROS_DOMAIN_VAL:-0}"; [[ -z "${ROS_CYCLONE_URI:-}" ]] || export CYCLONEDDS_URI="$ROS_CYCLONE_URI"
      /usr/bin/python3 "'$SCRIPT_DIR'/rl_locomotion_bridge.py" --cli stop
    ' | tee -a "$NAVIGATION_LOG" || true
else
  manage_independent_avoidance handoff STOP_BEFORE_VISUAL_HANDOFF | tee -a "$NAVIGATION_LOG"
fi
echo "Nav2 bridge stopped (code=$nav_result); starting visual docking (payload_mode=$payload_mode, rl_mode=$RL_MODE)."
/usr/bin/python3 "$SCRIPT_DIR/dashboard_telemetry.py" --stage align || true
set +e
if [[ "$RL_MODE" == true ]]; then
  env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_PROMPT_MODIFIER -u VIRTUAL_ENV \
    PYTHONUNBUFFERED=1 /bin/bash --noprofile --norc -c '
      set -eo pipefail
      export UNITREE_NET_IFACE="${ROS_NET_IFACE:-wlp4s0}"
      export ROS_DOMAIN_ID="${ROS_DOMAIN_VAL:-0}"
      set +u
      source "'$GO2_SETUP'"
      set -u
      export UNITREE_NET_IFACE="${ROS_NET_IFACE:-wlp4s0}" ROS_DOMAIN_ID="${ROS_DOMAIN_VAL:-0}"; [[ -z "${ROS_CYCLONE_URI:-}" ]] || export CYCLONEDDS_URI="$ROS_CYCLONE_URI"
      exec /usr/bin/python3 "'$SCRIPT_DIR'/rl_chassis_actions.py" \
        --mode dock-basket --execute --confirm AUTONOMOUS_BASKET_DOCK \
        --host "'$RGBD_HOST'" \
        --config "'$SCRIPT_DIR'/config/real_mission.local.yaml" \
        --stop-depth "'$BASKET_STOP_DEPTH'" \
        --final-advance-m "'$BASKET_FINAL_ADVANCE'" \
        --stop-bearing 7.0 --max-runtime 75.0 --timeout 2.0
    ' >"$DOCKING_LOG" 2>&1
  dock_result=$?
else
  env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_PROMPT_MODIFIER -u VIRTUAL_ENV \
    PYTHONUNBUFFERED=1 /bin/bash --noprofile --norc -c '
      set -eo pipefail
      export UNITREE_NET_IFACE="${ROS_NET_IFACE:-wlp4s0}"
      export ROS_DOMAIN_ID="${ROS_DOMAIN_VAL:-0}"
      set +u
      source "'$GO2_SETUP'"
      set -u
      export UNITREE_NET_IFACE="${ROS_NET_IFACE:-wlp4s0}" ROS_DOMAIN_ID="${ROS_DOMAIN_VAL:-0}"; [[ -z "${ROS_CYCLONE_URI:-}" ]] || export CYCLONEDDS_URI="$ROS_CYCLONE_URI"
      exec /usr/bin/python3 "'$SCRIPT_DIR'/go2_look_move_dock.py" \
        --execute --confirm AUTONOMOUS_BASKET_DOCK \
        --host "'$RGBD_HOST'" \
        --config "'$SCRIPT_DIR'/config/real_mission.local.yaml" \
        --stop-depth "'$BASKET_STOP_DEPTH'" \
        --final-advance-m "'$BASKET_FINAL_ADVANCE'" \
        --stop-bearing 7.0 --max-runtime 75.0 --timeout 2.0
    ' >"$DOCKING_LOG" 2>&1
  dock_result=$?
fi
set -e
tail -n 25 "$DOCKING_LOG"
if [[ $dock_result -ne 0 ]]; then
  echo "Visual docking failed (status $dock_result); Go2 was stopped; no drop was attempted." >&2
  exit "$dock_result"
fi
fi  # end of DIRECT_RETURN_DONE != true fallback block

if [[ "$payload_mode" == true ]]; then
  if [[ "$RETURN_PIPER_MODE" == true ]]; then
    /usr/bin/python3 "$SCRIPT_DIR/piper_return_guard.py" --check-piper-carry --require-payload
    echo "HELD PAYLOAD VISUAL DOCK READY: Go2 stopped at basket; starting lie-down + PiPER-L forward 30cm basket drop."
    if [[ "$RL_MODE" == true ]]; then
      echo "RL MODE: executing RL lie-down with dual hardware prone confirmation before basket drop..."
      if ! env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_PROMPT_MODIFIER -u VIRTUAL_ENV \
        /bin/bash --noprofile --norc -c '
          set -eo pipefail
          export UNITREE_NET_IFACE="${ROS_NET_IFACE:-wlp4s0}" ROS_DOMAIN_ID="${ROS_DOMAIN_VAL:-0}"
          set +u; source "'$GO2_SETUP'"; set -u; export UNITREE_NET_IFACE="${ROS_NET_IFACE:-wlp4s0}" ROS_DOMAIN_ID="${ROS_DOMAIN_VAL:-0}"; [[ -z "${ROS_CYCLONE_URI:-}" ]] || export CYCLONEDDS_URI="$ROS_CYCLONE_URI"
          exec /usr/bin/python3 "'$SCRIPT_DIR'/rl_locomotion_bridge.py" --cli lie
        '; then
        echo "ERROR: RL lie-down failed before basket drop; refusing arm extension (code=13)." >&2
        exit 13
      fi
      if ! /usr/bin/python3 "$SCRIPT_DIR/piper_basket_drop.py" \
        --skip-lie --execute --confirm PIPER_BASKET_DROP \
        --board-host "$BOARD_HOST" --transport wireless; then
        echo "ERROR: PiPER-L basket drop failed after Go2 prone (code=12); do NOT retry driving." >&2
        exit 12
      fi
    else
      if ! /usr/bin/python3 "$SCRIPT_DIR/piper_basket_drop.py" \
        --execute --confirm PIPER_BASKET_DROP \
        --board-host "$BOARD_HOST" --transport wireless; then
        echo "ERROR: PiPER-L basket drop failed (code=12)." >&2
        exit 12
      fi
    fi
    echo "HELD PAYLOAD BASKET DROP COMPLETE: Go2 lying safely, payload released into basket, PiPER-L returned to carry-ready."
  else
    env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_PROMPT_MODIFIER -u VIRTUAL_ENV \
      /bin/bash --noprofile --norc -c '
        set -eo pipefail
        export ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
        set +u
        source /opt/ros/humble/setup.bash
        source "'$SCRIPT_DIR'/install/d1_gateway_interfaces/setup.bash"
        set -u
        exec /usr/bin/python3 "'$SCRIPT_DIR'/d1_drop_action_worker.py" --check-only
      '
    echo "HELD PAYLOAD VISUAL DOCK READY: Go2 stopped, D1 still CARRY. No release was sent."
  fi
  exit 0
fi

echo "COMMISSIONING RETURN-ONLY COMPLETE: Nav2-to-visual basket docking finished with no payload or release."

#!/usr/bin/env bash
set -euo pipefail

# One-terminal supervisor for the complete Go2 + D1 live task.
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BOARD_HOST="${GO2_BOARD_HOST:-lzq@192.168.123.18}"
BOARD_MANAGER="${GO2_BOARD_MANAGER:-/home/lzq/Project/Go2_Codebase/integration/manage_go2_board_services.sh}"
GO2_SETUP="${GO2_NAV_SETUP:-/home/liuzeqi/EAI/go2/go2_ros2_nav/setup_go2_nav.sh}"
CONDA_ENV="${GO2_VISION_CONDA_ENV:-isaaclab}"
RUN_ROOT="$SCRIPT_DIR/output/integrated_supervisor/$(date +%Y%m%d_%H%M%S)"
GATEWAY_LOG="$RUN_ROOT/gateway.log"
PIPELINE_LOG="$RUN_ROOT/pipeline.log"
NAVIGATION_LOG="$RUN_ROOT/drop_return_navigation.log"
RETURN_LOG="$RUN_ROOT/drop_return_client.log"
PATROL_WATCH_LOG="$RUN_ROOT/patrol_target_watch.log"
target_class="yellow_cube"
watch_classes="yellow_cube"
mission_result_file=""
watch_result_file=""
stop_at_basket=false
keep_streamer=false
base_only_fixed_arm=false
fixed_wrist_demo=false
TASK_DASHBOARD=true
TASK_RGBD_RELAY="127.0.0.1:5606"
# ------------------------------ User settings ------------------------------
NAV_LINEAR_SPEED="0.14"
NAV_ANGULAR_SPEED="0.22"
# Switch only after a supervised front roundtrip is verified. Standalone
# demos keep their own conservative default; this controls task placement only.
FIXED_WRIST_FRONT_REACH_PROFILE="farther"
# Close-range visual docking and pickup staging retain their own limits.
# ---------------------------------------------------------------------------

usage() {
  cat <<'EOF'
Usage:
  ./run_integrated_real_task.sh --execute
  ./run_integrated_real_task.sh --execute-piper-pickup-stand --confirm ATTENDED_GO2_PIPER [--target-class CLASS] [--post-turn-lateral-distance M]
  ./run_integrated_real_task.sh --execute-return-to-drop
  ./run_integrated_real_task.sh --execute-pick-to-front-drop --confirm SUPERVISED_FRONT_DROP
  ./run_integrated_real_task.sh --execute-cycle-to-patrol --confirm SUPERVISED_CYCLE_TO_PATROL
  ./run_integrated_real_task.sh --commissioning-return-no-payload
  ./run_integrated_real_task.sh --commissioning-pick-fallback-cycle --confirm SUPERVISED_PICK_FALLBACK_CYCLE
  ./run_integrated_real_task.sh --execute-mvp-cycle --confirm SUPERVISED_MVP_CYCLE [--target-class CLASS] [--stop-at-basket] [--result-file FILE] [--watch-next-target]
  ./run_integrated_real_task.sh --discover-mission-target --confirm SUPERVISED_THREE_OBJECT_MISSION --remaining-classes CSV --watch-result-file FILE [--keep-streamer]
  ./run_integrated_real_task.sh --commissioning-return-only --confirm GO2_STANDING_NO_PAYLOAD --use-existing-localization
  ./run_integrated_real_task.sh --resume-lying-arm-pick left|right
  ./run_integrated_real_task.sh --status
  ./run_integrated_real_task.sh --arm-status
  ./run_integrated_real_task.sh --recover-stowed --confirm STOWED_MOVE
  ./run_integrated_real_task.sh --recover-stowed --confirm STOWED_MOVE --fixed-wrist-demo [--plan-only]
  ./run_integrated_real_task.sh --restore-manual-control --confirm GO2_ATTENDED
  ./run_integrated_real_task.sh --board-logs
  ./run_integrated_real_task.sh --stop-board --confirm SAFE_TO_STOP_D1

--execute starts board D1 -> front RGB-D -> local Go2 gateway -> visual pipeline.
--execute-return-to-drop runs the same pick flow, then, only after D1 reports a
held payload and Go2 has stood up, stops visual motion and lets bounded Nav2
return to the saved yellow-basket staging pose. It does not release the object.
--execute-pick-to-front-drop adds visual docking, a held-payload plan-only
check and the fixed forward release. It is locked until both the map return
and one supervised loaded drop are validated in the site config.
--execute-cycle-to-patrol then checks STOWED/EMPTY, returns to the pickup
region and starts bounded patrol. A second automatic pick is not yet enabled.
--commissioning-return-no-payload runs the same physical Go2 motion and map
return but deliberately skips the D1 pick. It is only for end-to-end flow
commissioning and never claims that an object was grasped.
--commissioning-pick-fallback-cycle tries one real pick. If D1 safely recovers
to empty STOWED after failure, Go2 continues with synthetic no-payload state:
map return, visual docking, empty arm preview/open/stow, then patrol entry.
If a real payload is held, it returns and docks but stops after held plan-only;
the first loaded release requires separate on-site approval.
--execute-mvp-cycle starts in the pickup area and runs one trial cycle: real
pick attempt, safe empty fallback if it fails, the same return/visual dock for
both outcomes, fixed forward drop or empty preview, and patrol-entry return.
It exits at patrol entry unless --watch-next-target is supplied; that option
walks bounded patrol until a new depth-verified target, then stops navigation.
--commissioning-return-only resumes only bounded map return from an
operator-verified standing/no-payload pose; it does not start visual follow or D1.
Return-to-drop modes require the saved-room localization to be running before
pickup. Nav2 handles path planning and replanning toward the basket staging pose.
--resume-lying-arm-pick starts D1 without the front streamer and directly runs
one arm pick from an operator-verified lying pose; no search/walk/turn is run.
Ctrl+C stops visual motion, the gateway, and the front streamer. D1 remains
running for safe recovery/inspection and must be stopped explicitly only after
READY_STOWED / EMPTY is verified.

--restore-manual-control publishes only FreeAvoid=OFF (API 2048). It never
sends velocity, STOPMOVE, stand, or lie commands. Use it only while physically
attending Go2; it restores the normal handheld-control mode after old Nav runs.
EOF
}

stop_local_group() {
  local pid=${1:-}
  [[ -n "$pid" ]] || return 0
  kill -INT -- "-$pid" 2>/dev/null || true
  for _ in $(seq 1 100); do
    kill -0 -- "-$pid" 2>/dev/null || return 0
    sleep 0.1
  done
  kill -TERM -- "-$pid" 2>/dev/null || true
}

restore_manual_control_mode() {
  env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_PROMPT_MODIFIER -u VIRTUAL_ENV \
    /bin/bash --noprofile --norc -c '
      set -eo pipefail
      export UNITREE_NET_IFACE=wlp4s0
      export ROS_DOMAIN_ID=0
      set +u
      source "'$GO2_SETUP'"
      set -u
      exec /usr/bin/python3 "'$SCRIPT_DIR'/restore_go2_manual_control.py" \
        --discovery-timeout 20.0 --confirm GO2_ATTENDED
    '
}

manage_independent_avoidance() {
  local operation=$1 confirmation=$2
  env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_PROMPT_MODIFIER -u VIRTUAL_ENV \
    /bin/bash --noprofile --norc -c '
      set -eo pipefail
      export UNITREE_NET_IFACE=wlp4s0 ROS_DOMAIN_ID=0
      set +u
      source "'$GO2_SETUP'"
      set -u
      exec /usr/bin/python3 "'$SCRIPT_DIR'/manage_return_obstacle_avoidance.py" \
        "$1" --confirm "$2"
    ' _ "$operation" "$confirmation"
}

check_patrol_ready_without_motion() {
  env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u VIRTUAL_ENV /bin/bash --noprofile --norc -c '
    set -eo pipefail
    export UNITREE_NET_IFACE=wlp4s0 ROS_DOMAIN_ID=0
    set +u
    source "'$GO2_SETUP'"
    source "'$SCRIPT_DIR'/install/d1_gateway_interfaces/setup.bash"
    set -u
    exec /usr/bin/python3 "'$SCRIPT_DIR'/return_payload_to_drop_zone.py" \
      --preflight-only --post-drop-empty --goal patrol-entry \
      --config "'$SCRIPT_DIR'/config/real_mission.local.yaml"
  '
}

start_commissioning_patrol_after_empty_demo() {
  local start_coverage=${1:-true}
  local wait_for_pickup=${2:-false}
  local entry_watch_file=""
  local entry_args=()
  [[ "$base_only_fixed_arm" != true ]] || entry_args+=(--base-only-fixed-arm)
  if [[ "$wait_for_pickup" == true ]]; then
    entry_watch_file="${watch_result_file:-$RUN_ROOT/entry_target.json}"
    [[ ! -e "$entry_watch_file" ]] || {
      echo "Refusing stale pickup confirmation: $entry_watch_file" >&2
      return 8
    }
    local class_args=()
    IFS=',' read -r -a class_args <<<"$watch_classes"
    setsid env PYTHONUNBUFFERED=1 "$conda_exe" run --no-capture-output -n "$CONDA_ENV" \
      python "$SCRIPT_DIR/trash_collection_pipeline.py" \
      --source network-rgbd --profile dog \
      --config "$SCRIPT_DIR/../vision/configs/runtime.yaml" \
      --model "$SCRIPT_DIR/../vision/weights/best.pt" \
      --output "$SCRIPT_DIR/output/patrol_target_watch" \
      --rgbd-host 192.168.123.18 --rgbd-port 5601 \
      --camera-height 0.399 --camera-pitch-down-deg 40.34 --headless --save-every 0 \
      --watch-target-classes "${class_args[@]}" --watch-result-file "$entry_watch_file" \
      --watch-consecutive 3 --watch-timeout 180.0 >"$PATROL_WATCH_LOG" 2>&1 &
    patrol_watch_pid=$!
    entry_args+=(--pickup-watch-result "$entry_watch_file")
    echo "Vision watching remaining classes BEFORE patrol-entry navigation: $watch_classes"
    /usr/bin/python3 "$SCRIPT_DIR/watch_camera_health.py" "$entry_watch_file" --timeout 30 || return 8
  fi
  # Preserve the pre-existing Nav2 patrol-entry and early visual handoff.
  setsid env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_PROMPT_MODIFIER -u VIRTUAL_ENV \
    PYTHONUNBUFFERED=1 /bin/bash --noprofile --norc -c '
      set -eo pipefail
      export UNITREE_NET_IFACE=wlp4s0 ROS_DOMAIN_ID=0
      set +u
      source "'$GO2_SETUP'"
      set -u
      exec ros2 launch "'$SCRIPT_DIR'/return_to_drop_navigation.launch.py" \
        use_existing_localization:=true speed:="'$NAV_LINEAR_SPEED'" angular_speed:="'$NAV_ANGULAR_SPEED'" use_rviz:=false
    ' >>"$NAVIGATION_LOG" 2>&1 &
  navigation_pid=$!
  if ! kill -0 "$navigation_pid" 2>/dev/null; then
    echo "Patrol-entry Nav2 failed to start." >&2
    return 7
  fi
  navigation_started=true
  check_patrol_ready_without_motion >>"$NAVIGATION_LOG" 2>&1 || return 7
  avoidance_lease=true
  manage_independent_avoidance prepare-disable ATTENDED_RETURN_AVOIDANCE_OFF >>"$NAVIGATION_LOG" 2>&1 || return 9
  env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_PROMPT_MODIFIER -u VIRTUAL_ENV \
    PYTHONUNBUFFERED=1 /bin/bash --noprofile --norc -c '
      set -eo pipefail
      export UNITREE_NET_IFACE=wlp4s0 ROS_DOMAIN_ID=0
      set +u
      source "'$GO2_SETUP'"
      source "'$SCRIPT_DIR'/install/d1_gateway_interfaces/setup.bash"
      set -u
      exec /usr/bin/python3 "'$SCRIPT_DIR'/return_payload_to_drop_zone.py" \
        --execute --post-drop-empty --goal patrol-entry \
        --config "'$SCRIPT_DIR'/config/real_mission.local.yaml" "${@}"
    ' _ "${entry_args[@]}" >>"$RETURN_LOG" 2>&1 || return 9
  if [[ "$wait_for_pickup" == true && -s "$entry_watch_file" ]]; then
    wait "$patrol_watch_pid" || return 8
    patrol_watch_pid=""
    stop_local_group "$navigation_pid"
    kill -0 -- "-$navigation_pid" 2>/dev/null && return 8
    wait "$navigation_pid" 2>/dev/null || true
    navigation_pid=""
    echo "PICKUP HANDOFF READY: target seen during entry; no waypoint or coverage wait."
    return 0
  fi
  if [[ "$wait_for_pickup" == true ]] && ! kill -0 "$patrol_watch_pid" 2>/dev/null; then
    echo "Vision watcher exited before target confirmation; refusing blind patrol." >&2
    return 8
  fi
  if [[ "$start_coverage" != true ]]; then
    echo "MVP CYCLE COMPLETE: Go2 reached patrol entry with D1 empty STOWED; stopping Nav2 before the next pickup session."
    return 0
  fi
  local patrol_start_result
  patrol_start_result=$(env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_PROMPT_MODIFIER -u VIRTUAL_ENV \
    /bin/bash --noprofile --norc -c '
      set -eo pipefail
      export UNITREE_NET_IFACE=wlp4s0 ROS_DOMAIN_ID=0
      set +u
      source "'$GO2_SETUP'"
      set -u
      timeout 15 ros2 service call /exploration/start std_srvs/srv/Trigger "{}"
    ' 2>&1) || return 9
  printf '%s\n' "$patrol_start_result" >>"$RETURN_LOG"
  grep -Eq 'success(:[[:space:]]*true|=True)' <<<"$patrol_start_result" || return 8
  if [[ "$wait_for_pickup" == true ]]; then
    echo "Bounded patrol is moving; looking for remaining classes: $watch_classes."
    wait "$patrol_watch_pid" || {
      echo "Patrol watcher ended without a depth-verified target; stopping the cycle." >&2
      return 8
    }
    patrol_watch_pid=""
    local patrol_stop_result
    patrol_stop_result=$(env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_PROMPT_MODIFIER -u VIRTUAL_ENV \
      /bin/bash --noprofile --norc -c '
        set -eo pipefail
        export UNITREE_NET_IFACE=wlp4s0 ROS_DOMAIN_ID=0
        set +u
        source "'$GO2_SETUP'"
        set -u
        timeout 15 ros2 service call /exploration/stop std_srvs/srv/Trigger "{}"
      ' 2>&1) || return 8
    printf '%s\n' "$patrol_stop_result" >>"$RETURN_LOG"
    grep -Eq 'success(:[[:space:]]*true|=True)' <<<"$patrol_stop_result" || return 8
    stop_local_group "$navigation_pid"
    if kill -0 -- "-$navigation_pid" 2>/dev/null; then
      echo "Patrol Nav2 publisher did not stop; refusing pickup handoff." >&2
      return 8
    fi
    wait "$navigation_pid" 2>/dev/null || true
    navigation_pid=""
    echo "PICKUP HANDOFF READY: patrol stopped and Nav2 motion publisher exited."
    return 0
  fi
  echo "COMMISSIONING CYCLE ACTIVE: Go2 reached patrol entry and bounded inspection started."
  wait "$navigation_pid"
}


run_mode=""
resume_side=""
mvp_watch_next=false
case "${1:-}" in
  --status)
    exec ssh "$BOARD_HOST" "$BOARD_MANAGER" status
    ;;
  --arm-status)
    exec ssh "$BOARD_HOST" "$BOARD_MANAGER" task-status
    ;;
  --recover-stowed)
    [[ "${2:-}" == "--confirm" && "${3:-}" == "STOWED_MOVE" ]] || {
      usage >&2
      exit 2
    }
    if [[ "${4:-}" == "--fixed-wrist-demo" ]]; then
      if [[ $# -eq 5 && "${5:-}" == "--plan-only" ]]; then
        exec bash "$SCRIPT_DIR/run_fixed_wrist_prepare.sh"
      elif [[ $# -eq 4 ]]; then
        echo "FIXED-WRIST EMPTY recovery: checked shoulder micro-adjustment if needed, then demo fold."
        echo "Physical arm motion: support D1, clear cables/path, keep emergency stop ready. No gripper action."
        exec bash "$SCRIPT_DIR/run_fixed_wrist_prepare.sh" --execute --confirm FIXED_WRIST_EMPTY_DEMO
      else
        usage >&2; exit 2
      fi
    fi
    [[ $# -eq 3 ]] || { usage >&2; exit 2; }
    exec ssh "$BOARD_HOST" "$BOARD_MANAGER" recover-stowed --confirm STOWED_MOVE
    ;;
  --restore-manual-control)
    [[ "${2:-}" == "--confirm" && "${3:-}" == "GO2_ATTENDED" && $# -eq 3 ]] || {
      usage >&2
      exit 2
    }
    [[ -r "$GO2_SETUP" ]] || {
      echo "Go2 ROS setup missing: $GO2_SETUP" >&2
      exit 2
    }
    exec env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_PROMPT_MODIFIER -u VIRTUAL_ENV \
      /bin/bash --noprofile --norc -c '
        set -eo pipefail
        export UNITREE_NET_IFACE=wlp4s0
        export ROS_DOMAIN_ID=0
        set +u
        source "'$GO2_SETUP'"
        set -u
        exec /usr/bin/python3 "'$SCRIPT_DIR'/restore_go2_manual_control.py" \
          --discovery-timeout 20.0 --confirm GO2_ATTENDED
      '
    ;;
  --board-logs)
    exec ssh -t "$BOARD_HOST" "$BOARD_MANAGER" logs
    ;;
  --stop-board)
    [[ "${2:-}" == "--confirm" && "${3:-}" == "SAFE_TO_STOP_D1" ]] || {
      usage >&2
      exit 2
    }
    exec ssh "$BOARD_HOST" "$BOARD_MANAGER" stop --confirm SAFE_TO_STOP_D1
    ;;
  --execute)
    [[ $# -eq 1 ]] || { usage >&2; exit 2; }
    run_mode="full"
    ;;
  --execute-piper-pickup-stand)
    shift
    exec bash "$SCRIPT_DIR/run_piper_small_area_test.sh" --execute "$@"
    ;;
  --execute-return-to-drop)
    [[ $# -eq 1 ]] || { usage >&2; exit 2; }
    run_mode="return"
    ;;
  --execute-pick-to-front-drop)
    [[ "${2:-}" == "--confirm" && "${3:-}" == "SUPERVISED_FRONT_DROP" && $# -eq 3 ]] || {
      usage >&2
      exit 2
    }
    run_mode="front_drop"
    ;;
  --execute-cycle-to-patrol)
    [[ "${2:-}" == "--confirm" && "${3:-}" == "SUPERVISED_CYCLE_TO_PATROL" && $# -eq 3 ]] || {
      usage >&2
      exit 2
    }
    run_mode="front_drop_patrol"
    ;;
  --commissioning-return-no-payload)
    [[ $# -eq 1 ]] || { usage >&2; exit 2; }
    run_mode="commissioning"
    ;;
  --commissioning-pick-fallback-cycle)
    [[ "${2:-}" == "--confirm" && "${3:-}" == "SUPERVISED_PICK_FALLBACK_CYCLE" && $# -eq 3 ]] || {
      usage >&2
      exit 2
    }
    run_mode="commissioning_fallback"
    ;;
  --execute-mvp-cycle)
    [[ "${2:-}" == "--confirm" && "${3:-}" == "SUPERVISED_MVP_CYCLE" ]] || {
      usage >&2
      exit 2
    }
    run_mode="mvp_cycle"
    shift 3
    while (( $# )); do
      case "$1" in
        --watch-next-target) mvp_watch_next=true; shift ;;
        --stop-at-basket) stop_at_basket=true; shift ;;
        --keep-streamer) keep_streamer=true; shift ;;
        --base-only-fixed-arm) base_only_fixed_arm=true; shift ;;
        --fixed-wrist-demo) fixed_wrist_demo=true; base_only_fixed_arm=true; shift ;;
        --target-class) target_class=${2:?missing class}; shift 2 ;;
        --result-file) mission_result_file=${2:?missing result path}; shift 2 ;;
        *) usage >&2; exit 2 ;;
      esac
    done
    [[ "$target_class" =~ ^(yellow_cube|zucchini|bowl)$ ]] || exit 2
    [[ "$stop_at_basket" != true || "$mvp_watch_next" != true ]] || exit 2
    ;;
  --discover-mission-target)
    [[ "${2:-}" == "--confirm" && "${3:-}" == "SUPERVISED_THREE_OBJECT_MISSION" ]] || exit 2
    run_mode="discover"
    shift 3
    while (( $# )); do
      case "$1" in
        --remaining-classes) watch_classes=${2:?missing remaining classes}; shift 2 ;;
        --watch-result-file) watch_result_file=${2:?missing result path}; shift 2 ;;
        --keep-streamer) keep_streamer=true; shift ;;
        --base-only-fixed-arm) base_only_fixed_arm=true; shift ;;
        --fixed-wrist-demo) fixed_wrist_demo=true; base_only_fixed_arm=true; shift ;;
        *) usage >&2; exit 2 ;;
      esac
    done
    [[ -n "$watch_result_file" && "$watch_classes" =~ ^(yellow_cube|zucchini|bowl)(,(yellow_cube|zucchini|bowl))*$ ]] || exit 2
    ;;
  --commissioning-return-only)
    [[ "${2:-}" == "--confirm" && \
      "${3:-}" == "GO2_STANDING_NO_PAYLOAD" && \
      "${4:-}" == "--use-existing-localization" && $# -eq 4 ]] || {
      usage >&2
      exit 2
    }
    exec "$SCRIPT_DIR/run_commissioning_return_only.sh" \
      --execute --confirm GO2_STANDING_NO_PAYLOAD --use-existing-localization
    ;;
  --resume-lying-arm-pick)
    [[ $# -eq 2 && ( "${2:-}" == "left" || "${2:-}" == "right" ) ]] || {
      usage >&2
      exit 2
    }
    run_mode="resume"
    resume_side=$2
    ;;
  *)
    usage >&2
    exit 2
    ;;
esac

[[ -r "$GO2_SETUP" ]] || { echo "Go2 ROS setup missing: $GO2_SETUP" >&2; exit 2; }
ssh -o BatchMode=yes -o ConnectTimeout=5 "$BOARD_HOST" true

if [[ ! -r "$SCRIPT_DIR/install/d1_gateway_interfaces/setup.bash" ]]; then
  "$SCRIPT_DIR/build_gateway_interfaces.sh"
fi

conda_exe=""
if [[ "$run_mode" == "discover" || "$run_mode" == "full" || "$run_mode" == "return" || "$run_mode" == "commissioning" || "$run_mode" == "commissioning_fallback" || "$run_mode" == "mvp_cycle" || "$run_mode" == "front_drop" || "$run_mode" == "front_drop_patrol" ]]; then
  conda_exe=$(command -v conda 2>/dev/null || true)
  if [[ -z "$conda_exe" ]]; then
    for candidate in /home/liuzeqi/miniconda3/bin/conda /home/liuzeqi/anaconda3/bin/conda; do
      if [[ -x "$candidate" ]]; then
        conda_exe=$candidate
        break
      fi
    done
  fi
  [[ -n "$conda_exe" ]] || { echo "conda executable not found" >&2; exit 2; }
fi

cat <<'EOF'
LIVE REAL-ROBOT START CONFIRMED
  - Go2 posture stable and motion area clear
  - D1 near STOWED, gripper empty, arm workspace clear
  - emergency stop immediately available
  - no Nav2/exploration/other Sport command publisher running
EOF
mkdir -p "$RUN_ROOT"
echo "Nav2 travel limits: ${NAV_LINEAR_SPEED} m/s, ${NAV_ANGULAR_SPEED} rad/s; visual docking limits unchanged."
gateway_pid=""
pipeline_pid=""
patrol_watch_pid=""
navigation_pid=""
navigation_started=false
avoidance_lease=false
tail_pid=""
cleaning=false
board_start_attempted=false

cleanup() {
  local status=$?
  [[ "$cleaning" == false ]] || exit "$status"
  cleaning=true
  trap - EXIT INT TERM
  echo "Stopping visual pipeline, Go2 gateway, navigation, and front RGB-D streamer..."
  # Stop motion ownership FIRST. Waiting for the perception process can take
  # ten seconds; the gateway must not advance a posture/arm stage meanwhile.
  stop_local_group "$gateway_pid"
  stop_local_group "$navigation_pid"
  stop_local_group "$pipeline_pid"
  stop_local_group "$patrol_watch_pid"
  [[ -z "$pipeline_pid" ]] || wait "$pipeline_pid" 2>/dev/null || true
  [[ -z "$gateway_pid" ]] || wait "$gateway_pid" 2>/dev/null || true
  [[ -z "$navigation_pid" ]] || wait "$navigation_pid" 2>/dev/null || true
  if [[ "$avoidance_lease" == true ]]; then
    manage_independent_avoidance stop-and-restore RESTORE_AVOIDANCE_AND_STOP \
      >>"$NAVIGATION_LOG" 2>&1 || {
      echo "CRITICAL: independent avoidance restoration was not verified." >&2
      status=5
    }
  fi
  if [[ "$navigation_started" == true ]]; then
    restore_manual_control_mode >>"$NAVIGATION_LOG" 2>&1 || {
      echo "WARNING: FreeAvoid OFF cleanup request failed; run --restore-manual-control while attending Go2." >&2
      [[ "$run_mode" != "mvp_cycle" ]] || status=5
    }
  fi
  if [[ "$board_start_attempted" == true && ( "$keep_streamer" != true || "$status" -ne 0 ) ]]; then
    ssh "$BOARD_HOST" "$BOARD_MANAGER" stop-streamer >/dev/null 2>&1 || true
  fi
  [[ -z "$tail_pid" ]] || kill "$tail_pid" 2>/dev/null || true
  echo "Local motion processes stopped. D1 remains running for state inspection/recovery."
  echo "Logs: $RUN_ROOT"
  exit "$status"
}
trap cleanup EXIT INT TERM

if [[ "$TASK_DASHBOARD" == true ]]; then
  bash "$SCRIPT_DIR/run_task_dashboard.sh" --open-once || exit 7
  export GO2_TASK_RGBD_RELAY="$TASK_RGBD_RELAY" GO2_TASK_DASHBOARD=1
  /usr/bin/python3 "$SCRIPT_DIR/dashboard_telemetry.py" --stage pickup || true
fi

if [[ "$run_mode" == "discover" || "$run_mode" == "return" || "$run_mode" == "commissioning" || "$run_mode" == "commissioning_fallback" || "$run_mode" == "mvp_cycle" || "$run_mode" == "front_drop" || "$run_mode" == "front_drop_patrol" ]]; then
  # This must fail *before* a real pick. Otherwise Go2 could finish with a
  # held object only to discover that the saved map goal is still a candidate.
  if ! /usr/bin/python3 - "$SCRIPT_DIR/config/real_mission.local.yaml" "$run_mode" <<'PY'
import sys
import yaml

with open(sys.argv[1], encoding="utf-8") as mission_file:
    mission = yaml.safe_load(mission_file)
pose = mission["drop_zone"]["staging_pose"]
if pose.get("validation") != "front_approach_nav_verified" and not (
    sys.argv[2] in ("commissioning_fallback", "mvp_cycle", "discover") and
    pose.get("validation") == "front_approach_candidate_pending_nav_verification"
):
    raise SystemExit(
        "Return refused before pickup: basket staging pose has not passed "
        "map-navigation verification; no robot command was sent."
    )
PY
  then
    exit 3
  fi
  if [[ "$run_mode" == "front_drop" || "$run_mode" == "front_drop_patrol" ]]; then
    if ! /usr/bin/python3 - "$SCRIPT_DIR/config/real_mission.local.yaml" <<'PY'
import math
import sys
import yaml

with open(sys.argv[1], encoding="utf-8") as mission_file:
    drop = yaml.safe_load(mission_file)["drop_zone"]["standing_drop"]
target = drop["bin_target_base_link"]
values = (target["x_m"], target["y_m"], target["z_m"])
if not (
    drop.get("enabled") is True
    and drop.get("validation") == "loaded_real_drop_verified"
    and all(math.isfinite(float(value)) for value in values)
    and all(abs(float(value) - expected) < 1e-6 for value, expected in
            zip(values, (0.70, 0.01, -0.225)))
):
    raise SystemExit(
        "Front-drop refused before pickup: loaded fixed-pose validation and "
        "the exact x=0.70/y=0.01/z=-0.225 target are required."
    )
PY
    then
      exit 3
    fi
  fi
  if ! env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_PROMPT_MODIFIER -u VIRTUAL_ENV \
    /bin/bash --noprofile --norc -c '
      set -eo pipefail
      export UNITREE_NET_IFACE=wlp4s0
      export ROS_DOMAIN_ID=0
      set +u
      source "'$GO2_SETUP'"
      set -u
      exec /usr/bin/python3 "'$SCRIPT_DIR'/check_return_localization.py"
    '; then
    echo "Return refused before pickup: saved-map localization is unavailable." >&2
    exit 3
  fi
fi

board_start_attempted=true
if [[ "$base_only_fixed_arm" == true ]]; then
  if [[ "$fixed_wrist_demo" == true ]]; then
    echo "FIXED-WRIST EMPTY DEMO: verifying folded arm through the already-active D1 stack."
    bash "$SCRIPT_DIR/run_fixed_wrist_demo.sh" --check-only || exit 6
  else
    echo "BASE-ONLY: fixed EMPTY arm secured by operator; D1 is not started or commanded."
  fi
  ssh "$BOARD_HOST" "$BOARD_MANAGER" start-camera --confirm CAMERA_ONLY
elif [[ "$run_mode" == "resume" ]]; then
  ssh "$BOARD_HOST" "$BOARD_MANAGER" start --confirm REAL_ROBOT_READY --d1-only
else
  ssh "$BOARD_HOST" "$BOARD_MANAGER" start --confirm REAL_ROBOT_READY
fi

# A listening board socket does not prove that the persistent dashboard relay
# has reconnected after camera restart. Never launch vision/navigation blind.
if [[ "$TASK_DASHBOARD" == true ]]; then
  /usr/bin/python3 "$SCRIPT_DIR/wait_front_rgbd_ready.py" --timeout 25 || exit 7
fi

# PickObject changed to carry the class selected by the Go2 front camera.
# Never start the motion gateway with a host/board ROS Action type mismatch.
if [[ "$base_only_fixed_arm" != true ]] && ! ssh "$BOARD_HOST" \
  "docker exec unitree-d1-manipulation-arm64 /usr/local/bin/d1-docker-entrypoint bash -lc 'set +u; source /opt/ros/humble/setup.bash; source /workspace/install/setup.bash; set -u; ros2 interface show d1_interfaces/action/PickObject'" \
  | grep -Fx 'string expected_class' >/dev/null; then
  echo "D1 PickObject Action is not upgraded on the board; refusing Go2 motion." >&2
  echo "Synchronize and rebuild the D1 stack before using this updated host gateway." >&2
  exit 6
fi

if [[ "$base_only_fixed_arm" != true ]] && ! ssh "$BOARD_HOST" \
  "docker exec unitree-d1-manipulation-arm64 /usr/local/bin/d1-docker-entrypoint bash -lc 'set +u; source /opt/ros/humble/setup.bash; source /workspace/install/setup.bash; set -u; ros2 interface show d1_manipulation/srv/DetectTarget'" \
  | grep -Fx 'string expected_class' >/dev/null; then
  echo "D1 DetectTarget class constraint is not upgraded; refusing Go2 motion." >&2
  exit 6
fi

if [[ "$run_mode" == "discover" ]]; then
  start_commissioning_patrol_after_empty_demo true true
  exit $?
fi

if ss -H -lun 2>/dev/null | grep -qE '(^|[[:space:]])127\.0\.0\.1:5602([[:space:]]|$)'; then
  echo "UDP 127.0.0.1:5602 is already occupied; stop the old Go2 gateway before retrying." >&2
  exit 3
fi

setsid env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_PROMPT_MODIFIER -u VIRTUAL_ENV \
  PYTHONUNBUFFERED=1 GATEWAY_RESUME_SIDE="$resume_side" \
  GATEWAY_BASE_ONLY="$base_only_fixed_arm" \
  GATEWAY_FIXED_WRIST_DEMO="$fixed_wrist_demo" \
  GATEWAY_COMMISSIONING_SKIP="$([[ "$run_mode" == "commissioning" || "$base_only_fixed_arm" == true ]] && echo 1 || echo 0)" \
  GATEWAY_COMMISSIONING_FALLBACK="$([[ "$base_only_fixed_arm" != true && ( "$run_mode" == "commissioning_fallback" || "$run_mode" == "mvp_cycle" ) ]] && echo 1 || echo 0)" \
  /bin/bash --noprofile --norc -c '
    set -eo pipefail
    export UNITREE_NET_IFACE=wlp4s0
    export ROS_DOMAIN_ID=0
    set +u
    source "'$GO2_SETUP'"
    set -u
    cd "'$SCRIPT_DIR'"
    gateway_args=(--execute)
    if [[ -n "${GATEWAY_RESUME_SIDE:-}" ]]; then
      gateway_args+=(--resume-lying-arm-pick "$GATEWAY_RESUME_SIDE")
    fi
    if [[ "${GATEWAY_COMMISSIONING_SKIP:-0}" == "1" ]]; then
      gateway_args+=(--commissioning-skip-arm-pick)
    fi
    if [[ "${GATEWAY_BASE_ONLY:-false}" == true ]]; then
      gateway_args+=(--base-only-fixed-arm)
    fi
    if [[ "${GATEWAY_FIXED_WRIST_DEMO:-false}" == true ]]; then
      gateway_args+=(--fixed-wrist-demo)
    fi
    if [[ "${GATEWAY_COMMISSIONING_FALLBACK:-0}" == "1" ]]; then
      gateway_args+=(--commissioning-fallback-after-pick)
    fi
    exec ./run_go2_task_gateway.sh "${gateway_args[@]}"
  ' >"$GATEWAY_LOG" 2>&1 &
gateway_pid=$!

gateway_ready=false
for _ in $(seq 1 200); do
  kill -0 "$gateway_pid" 2>/dev/null || break
  if [[ -f "$GATEWAY_LOG" ]] && grep -Fq 'LIVE direct-Sport gateway armed' "$GATEWAY_LOG"; then
    gateway_ready=true
    break
  fi
  sleep 0.1
done
if [[ "$gateway_ready" != true ]]; then
  echo "Go2 gateway failed during startup:" >&2
  cat "$GATEWAY_LOG" >&2
  exit 4
fi

if [[ "$run_mode" == "full" || "$run_mode" == "return" || "$run_mode" == "commissioning" || "$run_mode" == "commissioning_fallback" || "$run_mode" == "mvp_cycle" || "$run_mode" == "front_drop" || "$run_mode" == "front_drop_patrol" ]]; then
  setsid env PYTHONUNBUFFERED=1 "$conda_exe" run --no-capture-output -n "$CONDA_ENV" \
    "$SCRIPT_DIR/run_trash_collection_live.sh" --execute --target-class "$target_class" \
    >"$PIPELINE_LOG" 2>&1 &
  pipeline_pid=$!
else
  : >"$PIPELINE_LOG"
  echo "Direct lying-arm pick: front visual pipeline intentionally disabled" >"$PIPELINE_LOG"
fi

touch "$GATEWAY_LOG" "$PIPELINE_LOG" "$NAVIGATION_LOG" "$RETURN_LOG" "$PATROL_WATCH_LOG"
tail -n 20 -F "$GATEWAY_LOG" "$PIPELINE_LOG" "$NAVIGATION_LOG" "$RETURN_LOG" "$PATROL_WATCH_LOG" &
tail_pid=$!

set +e
if [[ "$run_mode" == "resume" ]]; then
  child_status=1
  while kill -0 "$gateway_pid" 2>/dev/null; do
    if grep -q "PAYLOAD TRANSPORT READY" "$GATEWAY_LOG"; then
      echo "Direct lying-arm pick completed: payload transport is ready."
      child_status=0
      break
    fi
    if grep -q "Visual follow STOP latched" "$GATEWAY_LOG"; then
      echo "Direct lying-arm pick stopped; inspect the Action detail above." >&2
      child_status=1
      break
    fi
    sleep 0.25
  done
elif [[ "$run_mode" == "full" ]]; then
  wait -n "$gateway_pid" "$pipeline_pid"
  child_status=$?
else
  child_status=1
  while kill -0 "$gateway_pid" 2>/dev/null && kill -0 "$pipeline_pid" 2>/dev/null; do
    if grep -q "PAYLOAD TRANSPORT READY" "$GATEWAY_LOG"; then
      child_status=0
      break
    fi
    if grep -q "Visual follow STOP latched" "$GATEWAY_LOG"; then
      echo "Pick flow stopped before payload return; inspect the Action detail above." >&2
      break
    fi
    sleep 0.25
  done

  if [[ $child_status -eq 0 ]]; then
    if [[ "$run_mode" == "commissioning" || "$run_mode" == "commissioning_fallback" || "$run_mode" == "mvp_cycle" ]]; then
      echo "Pick checkpoint reached; Go2 is standing. Determining held versus verified-empty payload before Nav2 handoff."
    else
      echo "Payload is held and Go2 is standing; transferring motion ownership to bounded Nav2."
    fi
    stop_local_group "$pipeline_pid"
    stop_local_group "$gateway_pid"
    if kill -0 -- "-$pipeline_pid" 2>/dev/null ||
      kill -0 -- "-$gateway_pid" 2>/dev/null; then
      echo "CRITICAL: pickup motion publisher did not stop; refusing Nav2 handoff." >&2
      exit 5
    fi
    wait "$pipeline_pid" 2>/dev/null || true
    wait "$gateway_pid" 2>/dev/null || true
    pipeline_pid=""
    gateway_pid=""
    if [[ "$run_mode" == "commissioning_fallback" || "$run_mode" == "mvp_cycle" ]]; then
      synthetic_pick=false
      [[ "$base_only_fixed_arm" != true ]] || synthetic_pick=true
      if grep -Fq 'PAYLOAD TRANSPORT READY [COMMISSIONING NO-PAYLOAD]' "$GATEWAY_LOG"; then
        synthetic_pick=true
        if [[ "$fixed_wrist_demo" == true ]]; then
          echo "Fixed-wrist EMPTY pickup gesture completed and folding verified; no real pick was attempted."
        elif [[ "$base_only_fixed_arm" == true ]]; then
          echo "Base-only EMPTY pickup simulation completed; no real pick was attempted."
        else
          echo "D1 failed its real pick but safely recovered EMPTY/STOWED; continuing without any physical payload."
        fi
      else
        echo "D1 reports a real held payload; no synthetic-payload or empty-drop branch will run."
      fi
      if [[ "$run_mode" != "mvp_cycle" && "$synthetic_pick" != true ]] &&
        ! /usr/bin/python3 - "$SCRIPT_DIR/config/real_mission.local.yaml" <<'PY'
import sys
import yaml

with open(sys.argv[1], encoding="utf-8") as mission_file:
    pose = yaml.safe_load(mission_file)["drop_zone"]["staging_pose"]
if pose.get("validation") != "front_approach_nav_verified":
    raise SystemExit(
        "REAL PAYLOAD STOP: basket map staging is not yet verified for loaded "
        "return. Keep D1 in CARRY; do not navigate or release automatically."
    )
PY
      then
        exit 6
      fi
      return_confirmation=GO2_STANDING_PAYLOAD_HELD
      [[ "$synthetic_pick" != true ]] || return_confirmation=GO2_STANDING_NO_PAYLOAD
      return_args=(--execute --confirm "$return_confirmation" --use-existing-localization)
      if [[ "$run_mode" == "mvp_cycle" && "$synthetic_pick" != true ]]; then
        return_args+=(--supervised-loaded-candidate \
          --confirm-loaded-candidate SUPERVISED_LOADED_CANDIDATE)
      fi
      /usr/bin/python3 "$SCRIPT_DIR/dashboard_telemetry.py" --stage return || true
      setsid "$SCRIPT_DIR/run_commissioning_return_only.sh" \
        "${return_args[@]}" \
        >"$NAVIGATION_LOG" 2>&1 &
      navigation_pid=$!
      wait "$navigation_pid"
      child_status=$?
      navigation_pid=""
      if [[ $child_status -eq 0 ]]; then
        env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_PROMPT_MODIFIER -u VIRTUAL_ENV \
          /bin/bash --noprofile --norc -c '
            set -eo pipefail
            export UNITREE_NET_IFACE=wlp4s0 ROS_DOMAIN_ID=0
            set +u
            source "'$GO2_SETUP'"
            set -u
            exec /usr/bin/python3 "'$SCRIPT_DIR'/check_go2_standing_still.py"
          ' >>"$RETURN_LOG" 2>&1
        child_status=$?
      fi
      if [[ $child_status -eq 0 && "$base_only_fixed_arm" == true ]]; then
        if [[ "$fixed_wrist_demo" == true ]]; then
          /usr/bin/python3 "$SCRIPT_DIR/dashboard_telemetry.py" --stage place || true
          echo "Fixed-wrist placement profile: $FIXED_WRIST_FRONT_REACH_PROFILE" >>"$RETURN_LOG"
          bash "$SCRIPT_DIR/run_fixed_wrist_demo.sh" --gesture front \
            --front-reach-profile "$FIXED_WRIST_FRONT_REACH_PROFILE" --execute \
            --confirm FIXED_WRIST_EMPTY_DEMO >>"$RETURN_LOG" 2>&1
          child_status=$?
        else
          echo "BASE-ONLY DROP SIMULATED: dock verified; NO arm or gripper command sent." >>"$RETURN_LOG"
        fi
      elif [[ $child_status -eq 0 ]]; then
        drop_args=(--plan-only-first --require-fixed-front-plan \
          --frame base_link --x 0.70 --y 0.01 --z -0.225)
        if [[ "$synthetic_pick" == true ]]; then
          drop_args+=(--empty-demo)
        elif [[ "$run_mode" != "mvp_cycle" ]]; then
          drop_args+=(--plan-only-no-action)
        fi
        env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_PROMPT_MODIFIER -u VIRTUAL_ENV \
          ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
          PYTHONUNBUFFERED=1 /bin/bash --noprofile --norc -c '
            set -eo pipefail
            set +u
            source /opt/ros/humble/setup.bash
            source "'$SCRIPT_DIR'/install/d1_gateway_interfaces/setup.bash"
            set -u
            exec /usr/bin/python3 "'$SCRIPT_DIR'/d1_drop_action_worker.py" "$@"
          ' _ "${drop_args[@]}" >"$RETURN_LOG" 2>&1
        child_status=$?
      fi
      if [[ $child_status -eq 0 && "$run_mode" == "mvp_cycle" ]]; then
        if [[ -n "$mission_result_file" ]]; then
          /usr/bin/python3 "$SCRIPT_DIR/three_object_mission.py" --write-cycle-result \
            "$mission_result_file" --class-name "$target_class" \
            --pickup-outcome "$([[ "$synthetic_pick" == true ]] && echo safe_empty_fallback || echo held)" \
            --log-directory "$RUN_ROOT" "$([[ "$fixed_wrist_demo" == true ]] && echo --fixed-wrist-demo || { [[ "$base_only_fixed_arm" == true ]] && echo --base-only || echo --normal-arm; })"
        fi
        if [[ "$base_only_fixed_arm" == true ]]; then
          if [[ "$fixed_wrist_demo" == true ]]; then
            echo "FIXED-WRIST EMPTY CYCLE COMPLETE: gestures returned folded; no real pickup/drop."
          else
            echo "BASE-ONLY CYCLE COMPLETE: visual dock reached, drop simulated, arm untouched."
          fi
        else
          echo "MVP FRONT DROP COMPLETE: D1 verified STOWED/EMPTY."
        fi
        if [[ "$stop_at_basket" == true ]]; then
          echo "Stopping at the basket; no patrol motion requested."
        elif [[ "$mvp_watch_next" == true ]]; then
          start_commissioning_patrol_after_empty_demo true true
        else
          start_commissioning_patrol_after_empty_demo false false
        fi
        child_status=$?
      elif [[ $child_status -eq 0 && "$synthetic_pick" == true ]]; then
        echo "EMPTY FRONT-ARM DEMO COMPLETE: D1 is STOWED/EMPTY; navigating back to bounded patrol."
        start_commissioning_patrol_after_empty_demo true
        child_status=$?
      elif [[ $child_status -eq 0 ]]; then
        echo "HELD DROP PLAN-ONLY PASS: real cargo remains gripped; first loaded release was NOT sent. Inspect the basket and authorize that separate step."
      else
        echo "COMMISSIONING CYCLE STOPPED: no further arm motion or patrol. Inspect $NAVIGATION_LOG and $RETURN_LOG" >&2
      fi
    elif [[ "$run_mode" == "front_drop" || "$run_mode" == "front_drop_patrol" ]]; then
      # The held return script owns Nav2, its independent avoidance lease and
      # the Nav2-to-visual handoff. Keep the front streamer alive for its
      # read-only basket watcher and final low-speed docking.
      setsid "$SCRIPT_DIR/run_commissioning_return_only.sh" \
        --execute --confirm GO2_STANDING_PAYLOAD_HELD --use-existing-localization \
        >"$NAVIGATION_LOG" 2>&1 &
      navigation_pid=$!
      wait "$navigation_pid"
      child_status=$?
      navigation_pid=""
      if [[ $child_status -eq 0 ]]; then
        env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_PROMPT_MODIFIER -u VIRTUAL_ENV \
          /bin/bash --noprofile --norc -c '
            set -eo pipefail
            export UNITREE_NET_IFACE=wlp4s0 ROS_DOMAIN_ID=0
            set +u
            source "'$GO2_SETUP'"
            set -u
            exec /usr/bin/python3 "'$SCRIPT_DIR'/check_go2_standing_still.py"
          ' >>"$RETURN_LOG" 2>&1
        child_status=$?
      fi
      if [[ $child_status -eq 0 ]]; then
        env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_PROMPT_MODIFIER -u VIRTUAL_ENV \
          PYTHONUNBUFFERED=1 /bin/bash --noprofile --norc -c '
            set -eo pipefail
            export ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
            set +u
            source /opt/ros/humble/setup.bash
            source "'$SCRIPT_DIR'/install/d1_gateway_interfaces/setup.bash"
            set -u
            exec /usr/bin/python3 "'$SCRIPT_DIR'/d1_drop_action_worker.py" \
              --plan-only-first --require-fixed-front-plan \
              --frame base_link --x 0.70 --y 0.01 --z -0.225
          ' >"$RETURN_LOG" 2>&1
        child_status=$?
      fi
      if [[ $child_status -eq 0 ]]; then
        echo "FRONT DROP COMPLETE: D1 reports STOWED/EMPTY."
        if [[ "$run_mode" == "front_drop_patrol" ]]; then
          setsid env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_PROMPT_MODIFIER -u VIRTUAL_ENV \
            PYTHONUNBUFFERED=1 /bin/bash --noprofile --norc -c '
              set -eo pipefail
              export UNITREE_NET_IFACE=wlp4s0 ROS_DOMAIN_ID=0
              set +u
              source "'$GO2_SETUP'"
              set -u
              exec ros2 launch "'$SCRIPT_DIR'/return_to_drop_navigation.launch.py" \
                use_existing_localization:=true \
                speed:="'$NAV_LINEAR_SPEED'" angular_speed:="'$NAV_ANGULAR_SPEED'" use_rviz:=false
            ' >>"$NAVIGATION_LOG" 2>&1 &
          navigation_pid=$!
          if ! kill -0 "$navigation_pid" 2>/dev/null; then
            echo "Patrol navigation stack failed during startup." >&2
            child_status=7
          else
            navigation_started=true
            check_patrol_ready_without_motion >>"$NAVIGATION_LOG" 2>&1
            child_status=$?
            if [[ $child_status -eq 0 ]]; then
              # An RPC timeout may hide an applied change; cleanup must still
              # restore avoidance after any attempted disable.
              avoidance_lease=true
              manage_independent_avoidance prepare-disable ATTENDED_RETURN_AVOIDANCE_OFF \
                >>"$NAVIGATION_LOG" 2>&1
              child_status=$?
            fi
            if [[ $child_status -eq 0 ]]; then
              env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_PROMPT_MODIFIER -u VIRTUAL_ENV \
                PYTHONUNBUFFERED=1 /bin/bash --noprofile --norc -c '
                  set -eo pipefail
                  export UNITREE_NET_IFACE=wlp4s0 ROS_DOMAIN_ID=0
                  set +u
                  source "'$GO2_SETUP'"
                  source "'$SCRIPT_DIR'/install/d1_gateway_interfaces/setup.bash"
                  set -u
                  exec /usr/bin/python3 "'$SCRIPT_DIR'/return_payload_to_drop_zone.py" \
                    --execute --post-drop-empty --goal patrol-entry \
                    --config "'$SCRIPT_DIR'/config/real_mission.local.yaml"
                ' >>"$RETURN_LOG" 2>&1
              child_status=$?
            fi
            if [[ $child_status -eq 0 ]]; then
              patrol_start_result=$(env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_PROMPT_MODIFIER -u VIRTUAL_ENV \
                /bin/bash --noprofile --norc -c '
                  set -eo pipefail
                  export UNITREE_NET_IFACE=wlp4s0 ROS_DOMAIN_ID=0
                  set +u
                  source "'$GO2_SETUP'"
                  set -u
                  timeout 15 ros2 service call /exploration/start std_srvs/srv/Trigger "{}"
                ' 2>&1)
              child_status=$?
              printf '%s\n' "$patrol_start_result" >>"$RETURN_LOG"
              if [[ $child_status -eq 0 ]] &&
                ! grep -Eq 'success(:[[:space:]]*true|=True)' <<<"$patrol_start_result"; then
                child_status=8
              fi
            fi
            if [[ $child_status -eq 0 ]]; then
              echo "PATROL ACTIVE: bounded coverage started after a real drop; automatic second-pick handoff is not yet enabled. Press Ctrl+C to stop."
              wait "$navigation_pid"
              child_status=$?
            fi
          fi
        fi
      else
        echo "FRONT DROP STOPPED: no patrol or second pick will start; inspect $NAVIGATION_LOG and $RETURN_LOG" >&2
      fi
    else
    ssh "$BOARD_HOST" "$BOARD_MANAGER" stop-streamer >/dev/null 2>&1 || true

    setsid env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_PROMPT_MODIFIER -u VIRTUAL_ENV \
      PYTHONUNBUFFERED=1 /bin/bash --noprofile --norc -c '
        set -eo pipefail
        export UNITREE_NET_IFACE=wlp4s0
        export ROS_DOMAIN_ID=0
        set +u
        source "'$GO2_SETUP'"
        set -u
        exec ros2 launch "'$SCRIPT_DIR'/return_to_drop_navigation.launch.py" \
          use_existing_localization:=true \
          speed:="'$NAV_LINEAR_SPEED'" angular_speed:="'$NAV_ANGULAR_SPEED'" use_rviz:=false
      ' >"$NAVIGATION_LOG" 2>&1 &
    navigation_pid=$!

    if ! kill -0 "$navigation_pid" 2>/dev/null; then
      echo "Drop-return navigation stack failed during startup:" >&2
      cat "$NAVIGATION_LOG" >&2
      child_status=7
    else
      navigation_started=true
      if ! restore_manual_control_mode >>"$NAVIGATION_LOG" 2>&1; then
        echo "Return navigation was not started because FreeAvoid OFF could not be requested; inspect $NAVIGATION_LOG" >&2
        child_status=9
      else
        env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_PROMPT_MODIFIER -u VIRTUAL_ENV \
          PYTHONUNBUFFERED=1 /bin/bash --noprofile --norc -c '
          set -eo pipefail
          export UNITREE_NET_IFACE=wlp4s0
          export ROS_DOMAIN_ID=0
          set +u
          source "'$GO2_SETUP'"
          source "'$SCRIPT_DIR'/install/d1_gateway_interfaces/setup.bash"
          set -u
          return_args=(
            --execute
            --config "'$SCRIPT_DIR'/config/real_mission.local.yaml"
          )
          if [[ "'$run_mode'" == "commissioning" ]]; then
            return_args+=(--commissioning-no-payload)
          fi
          exec /usr/bin/python3 "'$SCRIPT_DIR'/return_payload_to_drop_zone.py" \
            "${return_args[@]}"
        ' >"$RETURN_LOG" 2>&1
        child_status=$?
      fi
      if [[ $child_status -eq 0 && "$run_mode" == "commissioning" ]]; then
        env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_PROMPT_MODIFIER -u VIRTUAL_ENV \
          PYTHONUNBUFFERED=1 /bin/bash --noprofile --norc -c '
            set -eo pipefail
            export UNITREE_NET_IFACE=wlp4s0
            export ROS_DOMAIN_ID=0
            set +u
            source "'$GO2_SETUP'"
            source "'$SCRIPT_DIR'/install/d1_gateway_interfaces/setup.bash"
            set -u
            exec /usr/bin/python3 "'$SCRIPT_DIR'/return_payload_to_drop_zone.py" \
              --execute --commissioning-no-payload --goal patrol-entry \
              --config "'$SCRIPT_DIR'/config/real_mission.local.yaml"
          ' >>"$RETURN_LOG" 2>&1
        child_status=$?
      fi
      if [[ $child_status -eq 0 && "$run_mode" == "commissioning" ]]; then
        {
          echo "COMMISSIONING FAKE DROP COMPLETE: no payload and no gripper command; patrol re-entry reached; starting bounded pickup-area patrol."
          env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_PROMPT_MODIFIER -u VIRTUAL_ENV \
            /bin/bash --noprofile --norc -c '
              set -eo pipefail
              export UNITREE_NET_IFACE=wlp4s0
              export ROS_DOMAIN_ID=0
              set +u
              source "'$GO2_SETUP'"
              set -u
              timeout 15 ros2 service call /exploration/stop std_srvs/srv/Trigger "{}"
              sleep 1
              timeout 15 ros2 service call /exploration/start std_srvs/srv/Trigger "{}"
            '
        } >>"$RETURN_LOG" 2>&1
        patrol_status=$?
        if [[ $patrol_status -ne 0 ]] || \
          [[ $(grep -Eic 'success(:[[:space:]]*true|=True)' "$RETURN_LOG") -lt 2 ]]; then
          echo "Commissioning reached the basket, but bounded patrol did not start; inspect $RETURN_LOG" >&2
          child_status=8
        else
          echo "COMMISSIONING FULL CYCLE RUNNING: fake pick/drop complete; bounded pickup-area patrol is active. Press Ctrl+C to stop."
          wait "$navigation_pid"
          child_status=$?
        fi
      fi
    fi
    fi
  fi
fi
set -e
if [[ $child_status -ne 0 ]]; then
  echo "An integrated task process exited with status $child_status." >&2
fi
exit "$child_status"

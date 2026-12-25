#!/usr/bin/env bash
set -euo pipefail

# Run after sourcing the existing go2_ros2_nav/setup_go2_nav.sh.
# ------------------------------ User settings ------------------------------
COMMAND_PORT="5602"
MOTION_MODE="follow"
MAX_FORWARD="0.10"
MAX_LATERAL="0.00"
MAX_YAW_RATE="0.35"
# RGB-D arrives at about 2.5 Hz (0.4 s/frame). Keep this above the 1.0 s
# perception watchdog so ordinary network/inference jitter cannot false-stop.
PACKET_TIMEOUT="1.20"
MAX_MOTION_TIME="0.0"
MAX_TRANSLATION_DRIFT="0.30"
CENTER_CONFIRM_TIME="3.0"
CENTER_CONFIRM_FRAMES="3"
POST_CENTER_FORWARD_DISTANCE="0.20"
POST_CENTER_FORWARD_SPEED="0.08"
POST_CENTER_FORWARD_TIMEOUT="6.0"
POST_CENTER_FORWARD_MAX_CROSS_TRACK="0.05"
POST_CENTER_FORWARD_MAX_YAW_DRIFT_DEGREES="8.0"
POST_CENTER_FORWARD_CROSS_TRACK_GAIN="0.0"
POST_CENTER_FORWARD_CORRECTION_MAX_LATERAL="0.0"
POST_CENTER_FORWARD_YAW_GAIN="0.0"
POST_CENTER_FORWARD_CORRECTION_MAX_YAW_RATE="0.0"
SPORT_STATE_MAX_AGE="0.5"
SETTLE_ARGS=()
POST_CENTER_TURN_DEGREES="97.0"
POST_TURN_LATERAL_DISTANCE="0.18"
POST_TURN_LATERAL_SPEED="0.05"
POST_TURN_LATERAL_TIMEOUT="7.0"
POST_TURN_LATERAL_MAX_FORWARD_DRIFT="0.05"
POST_TURN_LATERAL_MAX_YAW_DRIFT_DEGREES="8.0"
POST_TURN_LATERAL_FORWARD_GAIN="0.5"
POST_TURN_LATERAL_YAW_GAIN="0.8"
POST_TURN_LATERAL_CORRECTION_MAX_FORWARD="0.025"
POST_TURN_LATERAL_CORRECTION_MAX_YAW_RATE="0.08"
POST_LATERAL_FORWARD_DISTANCE="0.10"
POST_LATERAL_FORWARD_SPEED="0.05"
POST_LATERAL_FORWARD_TIMEOUT="5.0"
POST_LATERAL_FORWARD_MAX_CROSS_TRACK="0.04"
POST_LATERAL_FORWARD_MAX_YAW_DRIFT_DEGREES="5.0"
POST_LATERAL_FORWARD_YAW_GAIN="0.8"
POST_LATERAL_FORWARD_CORRECTION_MAX_YAW_RATE="0.08"
POST_CENTER_TURN_YAW_RATE="0.20"
POST_CENTER_TURN_MIN_YAW_RATE="0.12"
# Coarse side staging: nominal 97deg hands off once about 90deg is reached.
POST_CENTER_TURN_TOLERANCE_DEGREES="7.0"
POST_CENTER_TURN_TIMEOUT="25.0"
POST_CENTER_MAX_DRIFT="0.10"
POST_CENTER_TURN_DRIFT_GAIN="0.0"
POST_CENTER_TURN_MAX_CORRECTION_SPEED="0.0"
MINIMUM_VISIBLE_TURN_CLEARANCE="0.50"
TURN_EMERGENCY_CLEARANCE="0.45"
TURN_CLEARANCE_MAX_AGE="0.75"
LIDAR_TOPIC="/utlidar/cloud_deskewed"
LIDAR_MAX_AGE="0.60"
MINIMUM_LIDAR_SWEEP_CLEARANCE="0.12"
LIDAR_EMERGENCY_CLEARANCE="0.06"
GO2_FOOTPRINT_HALF_LENGTH="0.48"
GO2_FOOTPRINT_HALF_WIDTH="0.25"
LIE_TRANSITION_TIME="2.0"
ARM_PICK_START_TIMEOUT="600.0"
ARM_PICK_FINISH_TIMEOUT="600.0"
ARM_TASK_STATUS_DISCOVERY_TIMEOUT="10.0"
ARM_PICK_ACTION="/arm/tasks/pick_object"
ARM_PICK_TRANSPORT="subprocess-fastrtps"
ARM_PICK_TARGET_FRAME="base_link"
ARM_PICK_FORWARD_M="0.0"
ARM_PICK_LATERAL_M="0.35"
ARM_PICK_HEIGHT_M="-0.20"
ARM_JOINT_TOPIC="/d1/joint_states"
ARM_LEGACY_JOINT_TOPIC="/joint_states"
ARM_JOINT_FEEDBACK_TIMEOUT="1.0"
ARM_STOWED_TOLERANCE_RAD="0.034906585"
STAND_RECOVERY_TIME="3.0"
BALANCE_SETTLE_TIME="1.5"
ROS_PYTHON="/usr/bin/python3"
TASK_ROS_DOMAIN_ID="0"
# ---------------------------------------------------------------------------

if [[ "${1:-}" != "--execute" ]]; then
  echo "Refusing live motion. First argument must be the exact --execute token." >&2
  exit 2
fi
shift
RESUME_ARGS=()
COMMISSIONING_ARGS=()
PICK_ARGS=(--auto-arm-pick)
USE_WIRELESS_DDS=false
while (( $# > 0 )); do
  case "$1" in
    --wireless)
      USE_WIRELESS_DDS=true
      shift
      ;;
    --post-turn-lateral-distance)
      [[ $# -ge 2 ]] || { echo "--post-turn-lateral-distance requires a value" >&2; exit 2; }
      POST_TURN_LATERAL_DISTANCE="$2"
      shift 2
      ;;
    --post-center-max-drift)
      [[ $# -ge 2 ]] || { echo "--post-center-max-drift requires a value" >&2; exit 2; }
      POST_CENTER_MAX_DRIFT="$2"
      shift 2
      ;;
    --post-center-turn-drift-gain)
      [[ $# -ge 2 ]] || { echo "--post-center-turn-drift-gain requires a value" >&2; exit 2; }
      POST_CENTER_TURN_DRIFT_GAIN="$2"
      shift 2
      ;;
    --post-center-turn-max-correction-speed)
      [[ $# -ge 2 ]] || { echo "--post-center-turn-max-correction-speed requires a value" >&2; exit 2; }
      POST_CENTER_TURN_MAX_CORRECTION_SPEED="$2"
      shift 2
      ;;
    --post-center-forward-max-cross-track)
      [[ $# -ge 2 ]] || { echo "--post-center-forward-max-cross-track requires a value" >&2; exit 2; }
      POST_CENTER_FORWARD_MAX_CROSS_TRACK="$2"
      shift 2
      ;;
    --post-center-forward-max-yaw-drift-degrees)
      [[ $# -ge 2 ]] || { echo "--post-center-forward-max-yaw-drift-degrees requires a value" >&2; exit 2; }
      POST_CENTER_FORWARD_MAX_YAW_DRIFT_DEGREES="$2"
      shift 2
      ;;
    --post-center-forward-cross-track-gain)
      [[ $# -ge 2 ]] || { echo "--post-center-forward-cross-track-gain requires a value" >&2; exit 2; }
      POST_CENTER_FORWARD_CROSS_TRACK_GAIN="$2"
      shift 2
      ;;
    --post-center-forward-correction-max-lateral)
      [[ $# -ge 2 ]] || { echo "--post-center-forward-correction-max-lateral requires a value" >&2; exit 2; }
      POST_CENTER_FORWARD_CORRECTION_MAX_LATERAL="$2"
      shift 2
      ;;
    --post-center-forward-yaw-gain)
      [[ $# -ge 2 ]] || { echo "--post-center-forward-yaw-gain requires a value" >&2; exit 2; }
      POST_CENTER_FORWARD_YAW_GAIN="$2"
      shift 2
      ;;
    --post-center-forward-correction-max-yaw-rate)
      [[ $# -ge 2 ]] || { echo "--post-center-forward-correction-max-yaw-rate requires a value" >&2; exit 2; }
      POST_CENTER_FORWARD_CORRECTION_MAX_YAW_RATE="$2"
      shift 2
      ;;
    --post-turn-lateral-max-forward-drift)
      [[ $# -ge 2 ]] || { echo "--post-turn-lateral-max-forward-drift requires a value" >&2; exit 2; }
      POST_TURN_LATERAL_MAX_FORWARD_DRIFT="$2"
      shift 2
      ;;
    --post-turn-lateral-max-yaw-drift-degrees)
      [[ $# -ge 2 ]] || { echo "--post-turn-lateral-max-yaw-drift-degrees requires a value" >&2; exit 2; }
      POST_TURN_LATERAL_MAX_YAW_DRIFT_DEGREES="$2"
      shift 2
      ;;
    --post-lateral-forward-max-cross-track)
      [[ $# -ge 2 ]] || { echo "--post-lateral-forward-max-cross-track requires a value" >&2; exit 2; }
      POST_LATERAL_FORWARD_MAX_CROSS_TRACK="$2"
      shift 2
      ;;
    --post-lateral-forward-max-yaw-drift-degrees)
      [[ $# -ge 2 ]] || { echo "--post-lateral-forward-max-yaw-drift-degrees requires a value" >&2; exit 2; }
      POST_LATERAL_FORWARD_MAX_YAW_DRIFT_DEGREES="$2"
      shift 2
      ;;
    --minimum-visible-turn-clearance)
      [[ $# -ge 2 ]] || { echo "--minimum-visible-turn-clearance requires a value" >&2; exit 2; }
      MINIMUM_VISIBLE_TURN_CLEARANCE="$2"
      shift 2
      ;;
    --turn-emergency-clearance)
      [[ $# -ge 2 ]] || { echo "--turn-emergency-clearance requires a value" >&2; exit 2; }
      TURN_EMERGENCY_CLEARANCE="$2"
      shift 2
      ;;
    --turn-clearance-max-age)
      [[ $# -ge 2 ]] || { echo "--turn-clearance-max-age requires a value" >&2; exit 2; }
      TURN_CLEARANCE_MAX_AGE="$2"
      shift 2
      ;;
    --lidar-max-age)
      [[ $# -ge 2 ]] || { echo "--lidar-max-age requires a value" >&2; exit 2; }
      LIDAR_MAX_AGE="$2"
      shift 2
      ;;
    --sport-state-max-age)
      [[ $# -ge 2 ]] || { echo "--sport-state-max-age requires a value" >&2; exit 2; }
      SPORT_STATE_MAX_AGE="$2"
      shift 2
      ;;
    --settle-between-stages)
      SETTLE_ARGS+=(--settle-between-stages)
      shift
      ;;
    --skip-post-turn-staging)
      SETTLE_ARGS+=(--skip-post-turn-staging)
      shift
      ;;
    --skip-post-lateral-forward)
      SETTLE_ARGS+=(--skip-post-lateral-forward)
      shift
      ;;
    --resume-lying-arm-pick)
      if [[ "${2:-}" != "left" && "${2:-}" != "right" ]]; then
        echo "--resume-lying-arm-pick requires left or right in D1 base_link." >&2
        exit 2
      fi
      RESUME_ARGS=(--resume-lying-arm-pick "$2")
      shift 2
      ;;
    --commissioning-skip-arm-pick)
      COMMISSIONING_ARGS+=(--commissioning-skip-arm-pick)
      shift
      ;;
    --commissioning-fallback-after-pick)
      COMMISSIONING_ARGS+=(--commissioning-fallback-after-pick)
      shift
      ;;
    --base-only-fixed-arm)
      [[ "${COMMISSIONING_ARGS[*]}" == *"--commissioning-skip-arm-pick"* ]] || exit 2
      COMMISSIONING_ARGS+=(--base-only-fixed-arm --lying-hold-seconds 5.0)
      shift
      ;;
    --fixed-wrist-demo)
      [[ "${COMMISSIONING_ARGS[*]}" == *"--base-only-fixed-arm"* ]] || exit 2
      COMMISSIONING_ARGS+=(--fixed-wrist-demo)
      shift
      ;;
    --piper-pick-handoff-file)
      [[ -n "${2:-}" ]] || exit 2
      PICK_ARGS=(--piper-pick-handoff-file "$2")
      shift 2
      ;;
    --resume-stationary-piper-pick)
      [[ "${PICK_ARGS[0]:-}" == "--piper-pick-handoff-file" && $# -ge 3 ]] || exit 2
      PICK_ARGS+=(--resume-stationary-piper-pick "$2" "$3")
      shift 3
      ;;
    --auto-piper-pick)
      PICK_ARGS=(--auto-piper-pick)
      shift
      ;;
    --piper-transport)
      [[ "${PICK_ARGS[0]:-}" == "--auto-piper-pick" && $# -ge 2 ]] || exit 2
      PICK_ARGS+=(--piper-transport "$2")
      shift 2
      ;;
    --piper-pick-confirm)
      [[ "${PICK_ARGS[0]:-}" == "--auto-piper-pick" && $# -ge 2 ]] || exit 2
      PICK_ARGS+=(--piper-pick-confirm "$2")
      shift 2
      ;;
    --piper-pick-result-dir)
      [[ "${PICK_ARGS[0]:-}" == "--auto-piper-pick" && $# -ge 2 ]] || exit 2
      PICK_ARGS+=(--piper-pick-result-dir "$2")
      shift 2
      ;;
    *)
      echo "Unexpected gateway arguments: $*" >&2
      exit 2
      ;;
  esac
done
if ! command -v ros2 >/dev/null 2>&1; then
  echo "ROS 2 is unavailable. Source go2_ros2_nav/setup_go2_nav.sh first." >&2
  exit 2
fi
if [[ ! -x "$ROS_PYTHON" ]]; then
  echo "ROS system Python is unavailable: $ROS_PYTHON" >&2
  exit 2
fi
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MANIPULATION_SETUP="$SCRIPT_DIR/install/d1_gateway_interfaces/setup.bash"
if [[ ! -f "$MANIPULATION_SETUP" ]]; then
  echo "Manipulation ROS interface setup is unavailable: $MANIPULATION_SETUP" >&2
  echo "Run ./build_gateway_interfaces.sh once, then retry." >&2
  exit 2
fi
# shellcheck disable=SC1090
set +u
source "$MANIPULATION_SETUP"
set -u
export ROS_DOMAIN_ID="$TASK_ROS_DOMAIN_ID"
if [[ "$USE_WIRELESS_DDS" == true ]]; then
  export RMW_IMPLEMENTATION="rmw_cyclonedds_cpp"
  export UNITREE_NET_IFACE="wlp4s0"
  export CYCLONEDDS_URI="file://$SCRIPT_DIR/config/cyclonedds_wireless.xml"
  unset ROS_LOCALHOST_ONLY
fi
if ! "$ROS_PYTHON" -c "import rclpy, d1_interfaces" >/dev/null 2>&1; then
  echo "ROS 2 Python modules are unavailable in $ROS_PYTHON." >&2
  echo "Do not use the Conda Python for the ROS control gateway." >&2
  exit 2
fi

cleanup() {
  :
}
trap cleanup EXIT INT TERM

"$ROS_PYTHON" "$SCRIPT_DIR/go2_sport_task_gateway.py" \
  --execute \
  "${RESUME_ARGS[@]}" \
  "${COMMISSIONING_ARGS[@]}" \
  --port "$COMMAND_PORT" \
  --motion-mode "$MOTION_MODE" \
  --max-forward "$MAX_FORWARD" \
  --max-lateral "$MAX_LATERAL" \
  --max-yaw-rate "$MAX_YAW_RATE" \
  --packet-timeout "$PACKET_TIMEOUT" \
  --max-motion-time "$MAX_MOTION_TIME" \
  --max-translation-drift "$MAX_TRANSLATION_DRIFT" \
  --center-confirm-time "$CENTER_CONFIRM_TIME" \
  --center-confirm-frames "$CENTER_CONFIRM_FRAMES" \
  --post-center-forward-distance "$POST_CENTER_FORWARD_DISTANCE" \
  --post-center-forward-speed "$POST_CENTER_FORWARD_SPEED" \
  --post-center-forward-timeout "$POST_CENTER_FORWARD_TIMEOUT" \
  --post-center-forward-max-cross-track "$POST_CENTER_FORWARD_MAX_CROSS_TRACK" \
  --post-center-forward-max-yaw-drift-degrees "$POST_CENTER_FORWARD_MAX_YAW_DRIFT_DEGREES" \
  --post-center-forward-cross-track-gain "$POST_CENTER_FORWARD_CROSS_TRACK_GAIN" \
  --post-center-forward-correction-max-lateral "$POST_CENTER_FORWARD_CORRECTION_MAX_LATERAL" \
  --post-center-forward-yaw-gain "$POST_CENTER_FORWARD_YAW_GAIN" \
  --post-center-forward-correction-max-yaw-rate "$POST_CENTER_FORWARD_CORRECTION_MAX_YAW_RATE" \
  --sport-state-max-age "$SPORT_STATE_MAX_AGE" \
  "${SETTLE_ARGS[@]}" \
  --post-center-turn-degrees "$POST_CENTER_TURN_DEGREES" \
  --post-center-turn-yaw-rate "$POST_CENTER_TURN_YAW_RATE" \
  --post-center-turn-min-yaw-rate "$POST_CENTER_TURN_MIN_YAW_RATE" \
  --post-center-turn-tolerance-degrees "$POST_CENTER_TURN_TOLERANCE_DEGREES" \
  --post-center-turn-timeout "$POST_CENTER_TURN_TIMEOUT" \
  --post-center-max-drift "$POST_CENTER_MAX_DRIFT" \
  --post-center-turn-drift-gain "$POST_CENTER_TURN_DRIFT_GAIN" \
  --post-center-turn-max-correction-speed "$POST_CENTER_TURN_MAX_CORRECTION_SPEED" \
  --post-turn-lateral-distance "$POST_TURN_LATERAL_DISTANCE" \
  --post-turn-lateral-speed "$POST_TURN_LATERAL_SPEED" \
  --post-turn-lateral-timeout "$POST_TURN_LATERAL_TIMEOUT" \
  --post-turn-lateral-max-forward-drift "$POST_TURN_LATERAL_MAX_FORWARD_DRIFT" \
  --post-turn-lateral-max-yaw-drift-degrees "$POST_TURN_LATERAL_MAX_YAW_DRIFT_DEGREES" \
  --post-turn-lateral-forward-gain "$POST_TURN_LATERAL_FORWARD_GAIN" \
  --post-turn-lateral-yaw-gain "$POST_TURN_LATERAL_YAW_GAIN" \
  --post-turn-lateral-correction-max-forward "$POST_TURN_LATERAL_CORRECTION_MAX_FORWARD" \
  --post-turn-lateral-correction-max-yaw-rate "$POST_TURN_LATERAL_CORRECTION_MAX_YAW_RATE" \
  --post-lateral-forward-distance "$POST_LATERAL_FORWARD_DISTANCE" \
  --post-lateral-forward-speed "$POST_LATERAL_FORWARD_SPEED" \
  --post-lateral-forward-timeout "$POST_LATERAL_FORWARD_TIMEOUT" \
  --post-lateral-forward-max-cross-track "$POST_LATERAL_FORWARD_MAX_CROSS_TRACK" \
  --post-lateral-forward-max-yaw-drift-degrees "$POST_LATERAL_FORWARD_MAX_YAW_DRIFT_DEGREES" \
  --post-lateral-forward-yaw-gain "$POST_LATERAL_FORWARD_YAW_GAIN" \
  --post-lateral-forward-correction-max-yaw-rate "$POST_LATERAL_FORWARD_CORRECTION_MAX_YAW_RATE" \
  --minimum-visible-turn-clearance "$MINIMUM_VISIBLE_TURN_CLEARANCE" \
  --turn-emergency-clearance "$TURN_EMERGENCY_CLEARANCE" \
  --turn-clearance-max-age "$TURN_CLEARANCE_MAX_AGE" \
  --lidar-topic "$LIDAR_TOPIC" \
  --lidar-max-age "$LIDAR_MAX_AGE" \
  --minimum-lidar-sweep-clearance "$MINIMUM_LIDAR_SWEEP_CLEARANCE" \
  --lidar-emergency-clearance "$LIDAR_EMERGENCY_CLEARANCE" \
  --go2-footprint-half-length "$GO2_FOOTPRINT_HALF_LENGTH" \
  --go2-footprint-half-width "$GO2_FOOTPRINT_HALF_WIDTH" \
  --lie-transition-time "$LIE_TRANSITION_TIME" \
  --arm-pick-start-timeout "$ARM_PICK_START_TIMEOUT" \
  --arm-pick-finish-timeout "$ARM_PICK_FINISH_TIMEOUT" \
  --arm-task-status-discovery-timeout "$ARM_TASK_STATUS_DISCOVERY_TIMEOUT" \
  "${PICK_ARGS[@]}" \
  --arm-pick-transport "$ARM_PICK_TRANSPORT" \
  --arm-pick-action "$ARM_PICK_ACTION" \
  --arm-pick-target-frame "$ARM_PICK_TARGET_FRAME" \
  --arm-pick-forward-m "$ARM_PICK_FORWARD_M" \
  --arm-pick-lateral-m "$ARM_PICK_LATERAL_M" \
  --arm-pick-height-m "$ARM_PICK_HEIGHT_M" \
  --arm-joint-topic "$ARM_JOINT_TOPIC" \
  --arm-legacy-joint-topic "$ARM_LEGACY_JOINT_TOPIC" \
  --arm-joint-feedback-timeout "$ARM_JOINT_FEEDBACK_TIMEOUT" \
  --arm-stowed-tolerance-rad "$ARM_STOWED_TOLERANCE_RAD" \
  --stand-recovery-time "$STAND_RECOVERY_TIME" \
  --balance-settle-time "$BALANCE_SETTLE_TIME"

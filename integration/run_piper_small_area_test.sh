#!/usr/bin/env bash
set -euo pipefail

# 小范围无线 PiPER-L 单轮闭环测试入口：
# Go2 站立起步 -> 前视视觉跟随靠近 -> 转身对位 -> 侧移微调(远5cm) -> 趴下
# -> 自动调用 PiPER-L 抓取并携物收回至候选 2 正向平衡位 -> 校验 PICK_LIFT_CARRY_HELD
# -> Go2 自动 StandUp + BalanceStand 站稳停住（不回篮、不放物）。
#
# ------------------------------ User settings ------------------------------
TRANSPORT="wireless"
BOARD_RGBD_HOST="192.168.123.117"
TARGET_CLASS="yellow_cube"
POST_TURN_LATERAL_DISTANCE="0.06"
POST_CENTER_FORWARD_MAX_CROSS_TRACK="0.09"
POST_CENTER_FORWARD_MAX_YAW_DRIFT_DEGREES="10.0"
POST_CENTER_FORWARD_CROSS_TRACK_GAIN="0.6"
POST_CENTER_FORWARD_CORRECTION_MAX_LATERAL="0.03"
POST_CENTER_FORWARD_YAW_GAIN="0.8"
POST_CENTER_FORWARD_CORRECTION_MAX_YAW_RATE="0.08"
POST_CENTER_MAX_DRIFT="0.20"
POST_CENTER_TURN_DRIFT_GAIN="0.8"
POST_CENTER_TURN_MAX_CORRECTION_SPEED="0.05"
POST_TURN_LATERAL_MAX_FORWARD_DRIFT="0.08"
POST_TURN_LATERAL_MAX_YAW_DRIFT_DEGREES="10.0"
POST_LATERAL_FORWARD_MAX_CROSS_TRACK="0.08"
POST_LATERAL_FORWARD_MAX_YAW_DRIFT_DEGREES="8.0"
MINIMUM_VISIBLE_TURN_CLEARANCE="0.40"
TURN_EMERGENCY_CLEARANCE="0.28"
TURN_CLEARANCE_MAX_AGE="1.20"
LIDAR_MAX_AGE="1.00"
SPORT_STATE_MAX_AGE="1.00"
GO2_SETUP="/home/liuzeqi/EAI/go2/go2_ros2_nav/setup_go2_nav.sh"
CONDA_ENV="isaaclab"
NET_IFACE="wlp4s0"
ROS_DOMAIN="0"
CONFIRM_TOKEN="ATTENDED_GO2_PIPER"
HEADLESS_PIPELINE="false"
TASK_DASHBOARD="true"
TASK_RGBD_RELAY="127.0.0.1:5606"
WRIST_MJPEG_URL="http://127.0.0.1:18866/stream.mjpg"
AUTO_STAND_ON_START="true"
# ---------------------------------------------------------------------------

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
PIPER_DIR="$REPO_ROOT/manipulation/piper_l"
CYCLONEDDS_WIRELESS_XML="$SCRIPT_DIR/config/cyclonedds_wireless.xml"

usage() {
  cat <<'EOF'
用法：
  bash integration/run_piper_small_area_test.sh --execute --confirm ATTENDED_GO2_PIPER \
    [--target-class yellow_cube|zucchini|bowl] [--post-turn-lateral-distance 0.13] [--headless]

说明：
  - 统一走无线模式（192.168.123.117），由 manipulation/piper_l/run_go2.sh 托管前后双相机与监视，不启动旧 D1 服务。
  - 启动前须确认：Go2 已稳态站立（mode=1）、PiPER-L 已处于贴背低惯量平衡位 [0°, 61°, -6°, 0°, -50°, 0°]、场地清空、急停就绪。
  - 侧身靠近距离默认 0.13m（较旧 D1 的 0.18m 远 5cm）；前视相机安装参数保持 0.399m / 40.34°。
  - 严格 fail-closed：PiPER-L 抓取若未通过板端 PICK_LIFT_CARRY_HELD 校验，Go2 保持卧倒静止不站立。
EOF
}

execute_flag=false
confirm_value=""
while (( $# > 0 )); do
  case "$1" in
    --execute)
      execute_flag=true
      shift
      ;;
    --confirm)
      [[ $# -ge 2 ]] || { usage >&2; exit 2; }
      confirm_value="$2"
      shift 2
      ;;
    --target-class)
      [[ $# -ge 2 ]] || { usage >&2; exit 2; }
      TARGET_CLASS="$2"
      shift 2
      ;;
    --post-turn-lateral-distance)
      [[ $# -ge 2 ]] || { usage >&2; exit 2; }
      POST_TURN_LATERAL_DISTANCE="$2"
      shift 2
      ;;
    --headless)
      HEADLESS_PIPELINE="true"
      shift
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "未知参数：$1" >&2
      usage >&2
      exit 2
      ;;
  esac
done

if [[ "$execute_flag" != true || "$confirm_value" != "$CONFIRM_TOKEN" ]]; then
  echo "拒绝启动实机运动：必须显式传入 --execute --confirm $CONFIRM_TOKEN" >&2
  usage >&2
  exit 2
fi
if [[ ! "$TARGET_CLASS" =~ ^(yellow_cube|zucchini|bowl)$ ]]; then
  echo "不支持的目标类别：$TARGET_CLASS（仅支持 yellow_cube / zucchini / bowl）" >&2
  exit 2
fi
[[ -r "$GO2_SETUP" ]] || { echo "缺少 Go2 ROS 环境脚本：$GO2_SETUP" >&2; exit 2; }
[[ -r "$CYCLONEDDS_WIRELESS_XML" ]] || { echo "缺少无线 CycloneDDS 配置：$CYCLONEDDS_WIRELESS_XML" >&2; exit 2; }
[[ -r "$PIPER_DIR/run_go2.sh" ]] || { echo "缺少 PiPER-L 启动脚本：$PIPER_DIR/run_go2.sh" >&2; exit 2; }

conda_exe=$(command -v conda 2>/dev/null || true)
if [[ -z "$conda_exe" ]]; then
  for candidate in /home/liuzeqi/miniconda3/bin/conda /home/liuzeqi/anaconda3/bin/conda; do
    if [[ -x "$candidate" ]]; then
      conda_exe="$candidate"
      break
    fi
  done
fi
[[ -n "$conda_exe" ]] || { echo "未找到 conda 可执行文件" >&2; exit 2; }

if ss -H -lun 2>/dev/null | grep -qE '(^|[[:space:]])127\.0\.0\.1:5602([[:space:]]|$)'; then
  echo "UDP 127.0.0.1:5602 已被占用，请先停止旧的 Go2 网关实例。" >&2
  exit 3
fi

RUN_ROOT="$SCRIPT_DIR/output/piper_small_area/$(date +%Y%m%d_%H%M%S)"
GATEWAY_LOG="$RUN_ROOT/gateway.log"
PIPELINE_LOG="$RUN_ROOT/pipeline.log"
PIPER_PICK_DIR="$RUN_ROOT/piper_pick"
PIPER_PICK_LOG="$PIPER_PICK_DIR/piper_pick.log"
mkdir -p "$PIPER_PICK_DIR"

echo "============================================================"
echo "小范围无线 PiPER-L 单轮闭环测试启动"
echo "  目标类别：$TARGET_CLASS"
echo "  无线板端：$BOARD_RGBD_HOST（前后双相机由 PiPER-L 托管）"
echo "  侧身靠近：$POST_TURN_LATERAL_DISTANCE m（较旧 0.18m 远 5cm）"
echo "  总览网页：http://127.0.0.1:8765（前视+识别框+腕相机）"
echo "  腕相机页：http://127.0.0.1:18866"
echo "  机械臂监视：http://127.0.0.1:18868"
echo "  运行日志：$RUN_ROOT"
echo "============================================================"

echo "[预检 1/3] 启动/复用板端 PiPER-L 无线相机、监视与通信状态（只读，不发运动指令）..."
bash "$PIPER_DIR/run_go2.sh" start --transport "$TRANSPORT"

if [[ "$TASK_DASHBOARD" == true ]]; then
  echo "[预检 2/3] 启动开发机网页监视器（http://127.0.0.1:8765）并确认前视 RGB-D 中继就绪..."
  bash "$SCRIPT_DIR/run_task_dashboard.sh" --open-once --wireless \
    --host "$BOARD_RGBD_HOST" --board "lzq@$BOARD_RGBD_HOST" \
    --wrist-mjpeg-url "$WRIST_MJPEG_URL" || exit 7
  export GO2_TASK_RGBD_RELAY="$TASK_RGBD_RELAY" GO2_TASK_DASHBOARD=1
  /usr/bin/python3 "$SCRIPT_DIR/wait_front_rgbd_ready.py" --timeout 25 || exit 7
fi

echo "[预检 3/3] 核验 Go2 站立静止状态（若当前趴卧则自动 StandUp -> BalanceStand）..."
if [[ "$AUTO_STAND_ON_START" == true ]]; then
  bash "$SCRIPT_DIR/go2_posture.sh" stand --wireless || exit 3
fi
if ! env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_PROMPT_MODIFIER -u VIRTUAL_ENV \
  /bin/bash --noprofile --norc -c '
    set -eo pipefail
    set +u
    source "$1"
    set -u
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    export UNITREE_NET_IFACE="$2"
    export ROS_DOMAIN_ID="$3"
    export CYCLONEDDS_URI="file://$4"
    unset ROS_LOCALHOST_ONLY
    exec /usr/bin/python3 "$5"
  ' _ "$GO2_SETUP" "$NET_IFACE" "$ROS_DOMAIN" "$CYCLONEDDS_WIRELESS_XML" "$SCRIPT_DIR/check_go2_standing_still.py"; then
  echo "预检未通过：Go2 未处于健康站立静止状态（请先让 Go2 稳态站立，PiPER-L 处于候选 2 正向平衡位后再试）。" >&2
  exit 3
fi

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

gateway_pid=""
pipeline_pid=""
tail_pid=""
cleaning=false

cleanup() {
  local status=$?
  [[ "$cleaning" == false ]] || exit "$status"
  cleaning=true
  trap - EXIT INT TERM
  echo "正在停止本地视觉跟随管线与 Go2 网关（保留板端相机与机械臂现场状态）..."
  stop_local_group "$pipeline_pid"
  [[ -z "$pipeline_pid" ]] || wait "$pipeline_pid" 2>/dev/null || true
  stop_local_group "$gateway_pid"
  [[ -z "$gateway_pid" ]] || wait "$gateway_pid" 2>/dev/null || true
  [[ -z "$tail_pid" ]] || kill "$tail_pid" 2>/dev/null || true
  echo "本次日志目录：$RUN_ROOT"
  exit "$status"
}
trap cleanup EXIT INT TERM

echo "[启动 1/2] 启动无线 Go2 Sport 任务网关（自动 PiPER-L 抓取 + 校验后自动站立）..."
setsid env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_PROMPT_MODIFIER -u VIRTUAL_ENV \
  PYTHONUNBUFFERED=1 \
  GW_GO2_SETUP="$GO2_SETUP" \
  GW_SCRIPT_DIR="$SCRIPT_DIR" \
  GW_POST_TURN_LATERAL_DISTANCE="$POST_TURN_LATERAL_DISTANCE" \
  GW_POST_CENTER_FORWARD_MAX_CROSS_TRACK="$POST_CENTER_FORWARD_MAX_CROSS_TRACK" \
  GW_POST_CENTER_FORWARD_MAX_YAW_DRIFT_DEGREES="$POST_CENTER_FORWARD_MAX_YAW_DRIFT_DEGREES" \
  GW_POST_CENTER_FORWARD_CROSS_TRACK_GAIN="$POST_CENTER_FORWARD_CROSS_TRACK_GAIN" \
  GW_POST_CENTER_FORWARD_CORRECTION_MAX_LATERAL="$POST_CENTER_FORWARD_CORRECTION_MAX_LATERAL" \
  GW_POST_CENTER_FORWARD_YAW_GAIN="$POST_CENTER_FORWARD_YAW_GAIN" \
  GW_POST_CENTER_FORWARD_CORRECTION_MAX_YAW_RATE="$POST_CENTER_FORWARD_CORRECTION_MAX_YAW_RATE" \
  GW_POST_CENTER_MAX_DRIFT="$POST_CENTER_MAX_DRIFT" \
  GW_POST_CENTER_TURN_DRIFT_GAIN="$POST_CENTER_TURN_DRIFT_GAIN" \
  GW_POST_CENTER_TURN_MAX_CORRECTION_SPEED="$POST_CENTER_TURN_MAX_CORRECTION_SPEED" \
  GW_POST_TURN_LATERAL_MAX_FORWARD_DRIFT="$POST_TURN_LATERAL_MAX_FORWARD_DRIFT" \
  GW_POST_TURN_LATERAL_MAX_YAW_DRIFT_DEGREES="$POST_TURN_LATERAL_MAX_YAW_DRIFT_DEGREES" \
  GW_POST_LATERAL_FORWARD_MAX_CROSS_TRACK="$POST_LATERAL_FORWARD_MAX_CROSS_TRACK" \
  GW_POST_LATERAL_FORWARD_MAX_YAW_DRIFT_DEGREES="$POST_LATERAL_FORWARD_MAX_YAW_DRIFT_DEGREES" \
  GW_MINIMUM_VISIBLE_TURN_CLEARANCE="$MINIMUM_VISIBLE_TURN_CLEARANCE" \
  GW_TURN_EMERGENCY_CLEARANCE="$TURN_EMERGENCY_CLEARANCE" \
  GW_TURN_CLEARANCE_MAX_AGE="$TURN_CLEARANCE_MAX_AGE" \
  GW_LIDAR_MAX_AGE="$LIDAR_MAX_AGE" \
  GW_SPORT_STATE_MAX_AGE="$SPORT_STATE_MAX_AGE" \
  GW_TRANSPORT="$TRANSPORT" \
  GW_CONFIRM_TOKEN="$CONFIRM_TOKEN" \
  GW_PIPER_PICK_DIR="$PIPER_PICK_DIR" \
  /bin/bash --noprofile --norc -c '
    set -eo pipefail
    set +u
    source "$GW_GO2_SETUP"
    set -u
    cd "$GW_SCRIPT_DIR"
    exec ./run_go2_task_gateway.sh --execute --wireless \
      --settle-between-stages \
      --skip-post-lateral-forward \
      --post-turn-lateral-distance "$GW_POST_TURN_LATERAL_DISTANCE" \
      --post-center-forward-max-cross-track "$GW_POST_CENTER_FORWARD_MAX_CROSS_TRACK" \
      --post-center-forward-max-yaw-drift-degrees "$GW_POST_CENTER_FORWARD_MAX_YAW_DRIFT_DEGREES" \
      --post-center-forward-cross-track-gain "$GW_POST_CENTER_FORWARD_CROSS_TRACK_GAIN" \
      --post-center-forward-correction-max-lateral "$GW_POST_CENTER_FORWARD_CORRECTION_MAX_LATERAL" \
      --post-center-forward-yaw-gain "$GW_POST_CENTER_FORWARD_YAW_GAIN" \
      --post-center-forward-correction-max-yaw-rate "$GW_POST_CENTER_FORWARD_CORRECTION_MAX_YAW_RATE" \
      --post-center-max-drift "$GW_POST_CENTER_MAX_DRIFT" \
      --post-center-turn-drift-gain "$GW_POST_CENTER_TURN_DRIFT_GAIN" \
      --post-center-turn-max-correction-speed "$GW_POST_CENTER_TURN_MAX_CORRECTION_SPEED" \
      --post-turn-lateral-max-forward-drift "$GW_POST_TURN_LATERAL_MAX_FORWARD_DRIFT" \
      --post-turn-lateral-max-yaw-drift-degrees "$GW_POST_TURN_LATERAL_MAX_YAW_DRIFT_DEGREES" \
      --post-lateral-forward-max-cross-track "$GW_POST_LATERAL_FORWARD_MAX_CROSS_TRACK" \
      --post-lateral-forward-max-yaw-drift-degrees "$GW_POST_LATERAL_FORWARD_MAX_YAW_DRIFT_DEGREES" \
      --minimum-visible-turn-clearance "$GW_MINIMUM_VISIBLE_TURN_CLEARANCE" \
      --turn-emergency-clearance "$GW_TURN_EMERGENCY_CLEARANCE" \
      --turn-clearance-max-age "$GW_TURN_CLEARANCE_MAX_AGE" \
      --lidar-max-age "$GW_LIDAR_MAX_AGE" \
      --sport-state-max-age "$GW_SPORT_STATE_MAX_AGE" \
      --auto-piper-pick \
      --piper-transport "$GW_TRANSPORT" \
      --piper-pick-confirm "$GW_CONFIRM_TOKEN" \
      --piper-pick-result-dir "$GW_PIPER_PICK_DIR"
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
  echo "Go2 网关启动失败：" >&2
  cat "$GATEWAY_LOG" >&2
  exit 4
fi

echo "[启动 2/2] 启动前视 RGB-D 视觉跟随管线（目标：$TARGET_CLASS，源：$BOARD_RGBD_HOST:5601）..."
pipeline_extra=()
if [[ "$HEADLESS_PIPELINE" == true ]]; then
  pipeline_extra+=(--headless)
fi
setsid env PYTHONUNBUFFERED=1 "$conda_exe" run --no-capture-output -n "$CONDA_ENV" \
  "$SCRIPT_DIR/run_trash_collection_live.sh" --execute \
  --target-class "$TARGET_CLASS" \
  --rgbd-host "$BOARD_RGBD_HOST" \
  "${pipeline_extra[@]}" \
  >"$PIPELINE_LOG" 2>&1 &
pipeline_pid=$!

touch "$GATEWAY_LOG" "$PIPELINE_LOG" "$PIPER_PICK_LOG"
tail -n 20 -F "$GATEWAY_LOG" "$PIPELINE_LOG" "$PIPER_PICK_LOG" &
tail_pid=$!

set +e
child_status=1
while kill -0 "$gateway_pid" 2>/dev/null; do
  if grep -Fq "PAYLOAD TRANSPORT READY" "$GATEWAY_LOG"; then
    child_status=0
    break
  fi
  if grep -Fq "Visual follow STOP latched" "$GATEWAY_LOG"; then
    echo "任务已按 fail-closed 锁停，请查看上方日志与现场状态（若在抓取阶段失败，Go2 保持卧倒）。" >&2
    child_status=1
    break
  fi
  if [[ -n "$pipeline_pid" ]] && ! kill -0 "$pipeline_pid" 2>/dev/null; then
    if ! grep -Fq "AUTO PIPER-L PICK STARTED" "$GATEWAY_LOG"; then
      echo "前视视觉管线在进入机械臂抓取前异常退出，停止任务。" >&2
      child_status=1
      break
    fi
  fi
  sleep 0.25
done
set -e

if [[ $child_status -eq 0 ]]; then
  echo "============================================================"
  echo "[小范围单轮闭环完成]"
  echo "  已完成：前视识别靠近 -> 转身对位 -> 侧移(${POST_TURN_LATERAL_DISTANCE}m) -> 趴下 -> PiPER-L 抓取携物收回 -> Go2 自动站立稳态保持"
  echo "  当前状态：Go2 保持 BalanceStand (mode=1) 站立静止，PiPER-L 保持候选 2 正向平衡夹持使能（未执行回篮与放物）"
  echo "  核验结果：$PIPER_PICK_DIR/verified_pick_result.json"
  echo "============================================================"
fi
exit "$child_status"

#!/usr/bin/env bash
set -euo pipefail

# Go2 + PiPER-L 开放世界多物体捡垃圾一键编排脚本
# 严格遵守 Python 环境硬隔离：
#   - 视觉推理服务 (18875) & 前视检测流：conda isaaclab
#   - ROS 2 导航 / 50Hz 底盘 / 总编排器：/usr/bin/python3 + setup_go2_nav.sh

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "$SCRIPT_DIR/../.." && pwd)"
# 加载本机 .env.local 并自动探测本机 Wi-Fi IP / ROS2 / Conda Python
# shellcheck source=../../scripts/load_local_env.sh
source "$REPO_ROOT/scripts/load_local_env.sh"

ISAACLAB_PY="$GO2_ISAACLAB_PY"
SYSTEM_PY="/usr/bin/python3"
GO2_SETUP="$GO2_SETUP"

PROMPTS_CONFIG="$REPO_ROOT/vision/config/open_trash_prompts.yaml"
YOLOE_PORT="${GO2_YOLOE_PORT:-18875}"
DEV_IP="$GO2_DEV_IP"
RGBD_HOST="$GO2_RGBD_HOST"
BOARD_HOST="$GO2_BOARD_HOST"
RELAY_ADDR="${GO2_TASK_RGBD_RELAY:-127.0.0.1:5606}"
RUN_DIR="$REPO_ROOT/integration/logs/open_trash_$(date +%Y%m%d_%H%M%S)"

IS_DRY_RUN=false
MOTION_BACKEND="${GO2_MOTION_BACKEND:-sport}"
_args=("$@")
for ((i=0; i<${#_args[@]}; i++)); do
  if [[ "${_args[$i]}" == "--resume-from" && $((i+1)) -lt ${#_args[@]} ]]; then
    RUN_DIR="${_args[$((i+1))]}"
  elif [[ "${_args[$i]}" == "--motion-backend" && $((i+1)) -lt ${#_args[@]} ]]; then
    MOTION_BACKEND="${_args[$((i+1))]}"
  elif [[ "${_args[$i]}" == "--dry-run" ]]; then
    IS_DRY_RUN=true
  fi
done
RELAY_HOST="${RELAY_ADDR%:*}"
RELAY_PORT="${RELAY_ADDR##*:}"
STATE_FILE="$RUN_DIR/front_detector_state.json"
LOCK_FILE="$RUN_DIR/approach_lock.json"
READY_FILE="$RUN_DIR/front_detector_ready.json"

mkdir -p "$RUN_DIR"

STARTED_SERVER_PID=""
STARTED_FRONT_PID=""

cleanup() {
  if [[ -n "$STARTED_FRONT_PID" ]]; then
    kill "$STARTED_FRONT_PID" 2>/dev/null || true
    wait "$STARTED_FRONT_PID" 2>/dev/null || true
  fi
}
trap cleanup EXIT INT TERM

if [[ "$IS_DRY_RUN" != true ]]; then
  # 0. 清理残留 front_yoloe_detector 进程，避免多实例抢占/污染 state 文件
  pkill -f "front_yoloe_detector.py" 2>/dev/null || true
  sleep 0.5

  # 1. 确保板端双相机 (5601) 与本机监看台中继 (127.0.0.1:5606) 先于前视检测流就绪（修复冷启动时序倒挂）
  if ! GO2_TASK_RGBD_RELAY="$RELAY_ADDR" "$SYSTEM_PY" "$REPO_ROOT/integration/wait_front_rgbd_ready.py" --timeout 2 >/dev/null 2>&1; then
    echo "[OPEN-TRASH] 正在启动/复用板端双相机 (:5601) 与本机监看中继 ($RELAY_ADDR)..."
    GO2_MOTION_BACKEND="$MOTION_BACKEND" bash "$REPO_ROOT/manipulation/piper_l/run_go2.sh" start --transport wireless
    DASH_NET_FLAG="--wireless"
    if [[ "$MOTION_BACKEND" == "rl" || "$MOTION_BACKEND" == "RL" ]]; then
      DASH_NET_FLAG="--rl"
    fi
    GO2_MOTION_BACKEND="$MOTION_BACKEND" bash "$REPO_ROOT/integration/run_task_dashboard.sh" --open-once "$DASH_NET_FLAG" \
      --host "$RGBD_HOST" --board "$BOARD_HOST" \
      --wrist-mjpeg-url "http://127.0.0.1:18866/stream.mjpg"
    GO2_TASK_RGBD_RELAY="$RELAY_ADDR" "$SYSTEM_PY" "$REPO_ROOT/integration/wait_front_rgbd_ready.py" --timeout 15
  fi

  # 2. 检查或启动常驻 YOLOE 统一推理服务（若已运行服务词表与配置不一致，自动重启热加载新词表）
  NEED_START_YOLOE=false
  if ! curl -sf "http://127.0.0.1:${YOLOE_PORT}/health" >/dev/null 2>&1; then
    NEED_START_YOLOE=true
  else
    if ! "$SYSTEM_PY" - "$PROMPTS_CONFIG" "$YOLOE_PORT" <<'CHKPY' 2>/dev/null
import json, sys, urllib.request, yaml
cfg = yaml.safe_load(open(sys.argv[1], encoding="utf-8")) or {}
want_pos = sorted(str(x).strip() for x in (cfg.get("positive_prompts") or []) if str(x).strip())
want_neg = sorted(str(x).strip() for x in (cfg.get("negative_prompts") or []) if str(x).strip())
with urllib.request.urlopen(f"http://127.0.0.1:{sys.argv[2]}/health", timeout=2.0) as r:
    h = json.loads(r.read().decode("utf-8"))
cur_pos = sorted(str(x).strip() for x in (h.get("positive_prompts") or []))
cur_neg = sorted(str(x).strip() for x in (h.get("negative_prompts") or []))
if cur_pos != want_pos or cur_neg != want_neg or not bool(h.get("supports_containment_suppress")) or not bool(h.get("supports_negative_boxes")) or not bool(h.get("wrist_closeup_synonym_fallback")):
    sys.exit(1)
sys.exit(0)
CHKPY
    then
      echo "[开放世界任务] 检测到 YOLOE 词表配置已更新，重启常驻视觉服务 (:${YOLOE_PORT}) 加载最新目标词表..."
      pkill -f "open_vocab_yoloe_server.py" 2>/dev/null || true
      sleep 1.0
      NEED_START_YOLOE=true
    fi
  fi
  if [[ "$NEED_START_YOLOE" == true ]]; then
    echo "[开放世界任务] 启动常驻 YOLOE-11m-seg 推理服务 (0.0.0.0:${YOLOE_PORT})..."
    "$ISAACLAB_PY" "$REPO_ROOT/vision/open_vocab_yoloe_server.py" \
      --config "$PROMPTS_CONFIG" --host 0.0.0.0 --port "$YOLOE_PORT" \
      >"$RUN_DIR/yoloe_server.log" 2>&1 &
    STARTED_SERVER_PID=$!
    for _ in $(seq 1 40); do
      if curl -sf "http://127.0.0.1:${YOLOE_PORT}/health" >/dev/null 2>&1; then
        break
      fi
      sleep 0.5
    done
    if ! curl -sf "http://127.0.0.1:${YOLOE_PORT}/health" >/dev/null 2>&1; then
      echo "[开放世界任务-错误] YOLOE 推理服务启动失败，请查看 $RUN_DIR/yoloe_server.log" >&2
      exit 2
    fi
  fi

  # 3. 启动开放词汇前视检测流（conda isaaclab，直连本机 127.0.0.1:5606 中继并复用 18875 单份显存）
  echo "[OPEN-TRASH] 启动前视开放词汇检测流 (relay=${RELAY_HOST}:${RELAY_PORT}, lock=$LOCK_FILE)..."
  GO2_RGBD_HOST="$RELAY_HOST" \
  GO2_TASK_RGBD_RELAY="$RELAY_ADDR" \
  GO2_TASK_DASHBOARD="${GO2_TASK_DASHBOARD:-1}" \
  "$ISAACLAB_PY" "$SCRIPT_DIR/front_yoloe_detector.py" \
    --prompts-config "$PROMPTS_CONFIG" \
    --rgbd-host "$RELAY_HOST" \
    --rgbd-port "$RELAY_PORT" \
    --vision-url "http://127.0.0.1:${YOLOE_PORT}/infer_front" \
    --state-file "$STATE_FILE" \
    --lock-file "$LOCK_FILE" \
    --ready-file "$READY_FILE" \
    >"$RUN_DIR/front_yoloe_detector.log" 2>&1 &
  STARTED_FRONT_PID=$!

  # 等待前视检测器首帧状态就绪（防止未出帧时直接零检出早停）
  "$SYSTEM_PY" - "$STATE_FILE" <<'WAITPY'
import json, sys, time
from pathlib import Path
state_path = Path(sys.argv[1])
deadline = time.monotonic() + 18.0
last_err = ""
while time.monotonic() < deadline:
    if state_path.is_file():
        try:
            data = json.loads(state_path.read_text(encoding="utf-8"))
            if data.get("camera_ok") is True:
                print("[OPEN-TRASH] 前视相机检测流已就绪 (camera_ok=true)", flush=True)
                sys.exit(0)
            last_err = str(data.get("error") or "")
        except Exception as e:
            last_err = str(e)
    time.sleep(0.5)
print(f"[OPEN-TRASH ERROR] 前视检测流未就绪 (camera_ok!=true, last_err={last_err})", file=sys.stderr)
sys.exit(2)
WAITPY
fi

# 4. 运行 ROS 2 侧定额/清场总编排器（严格使用 /usr/bin/python3）
if [[ -r "$GO2_SETUP" ]]; then
  set +u
  source "$GO2_SETUP"
  set -u
elif [[ "$IS_DRY_RUN" != true ]]; then
  echo "[OPEN-TRASH ERROR] 缺少 Go2 ROS 2 环境脚本: $GO2_SETUP" >&2
  exit 2
fi

if [[ "$MOTION_BACKEND" == "rl" || "$MOTION_BACKEND" == "RL" ]]; then
  export RMW_IMPLEMENTATION="rmw_cyclonedds_cpp"
  export UNITREE_NET_IFACE="lo"
  export ROS_DOMAIN_ID="${GO2_RL_LOCAL_DOMAIN_ID:-10}"
  export CYCLONEDDS_URI="file://$REPO_ROOT/integration/config/cyclonedds_local_lo.xml"
  unset ROS_LOCALHOST_ONLY
fi

# 严禁使用 exec 替换当前 shell，否则上方 trap cleanup EXIT 永远不会触发导致 front_yoloe_detector 后台泄漏
set +e
"$SYSTEM_PY" "$SCRIPT_DIR/open_trash_mission.py" \
  --run-dir "$RUN_DIR" \
  --prompts-config "$PROMPTS_CONFIG" \
  --detector-state-file "$STATE_FILE" \
  --dev-yoloe-wrist-url "http://${DEV_IP}:${YOLOE_PORT}/infer_wrist" \
  "$@"
MISSION_RC=$?
set -e
exit "$MISSION_RC"

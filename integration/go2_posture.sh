#!/usr/bin/env bash
set -euo pipefail

# Go2 无线/有线命令行姿态控制工具（无需遥控器）：
#   bash integration/go2_posture.sh status           # 只读查看模式、电量、温度、力矩
#   bash integration/go2_posture.sh stand [--wired]  # StandUp -> BalanceStand (mode=1) 并核验
#   bash integration/go2_posture.sh lie   [--wired]  # StandDown (mode=5/7) 趴卧卸力并核验
#
# ------------------------------ User settings ------------------------------
GO2_SETUP="/home/liuzeqi/EAI/go2/go2_ros2_nav/setup_go2_nav.sh"
NET_IFACE_WIRELESS="wlp4s0"
NET_IFACE_WIRED="enp3s0"
ROS_DOMAIN="0"
MAX_MOTOR_TEMP_FOR_STAND="78"
STANDUP_WAIT_S="2.0"
BALANCE_WAIT_S="0.8"
STANDDOWN_WAIT_S="1.9"
# ---------------------------------------------------------------------------

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CYCLONEDDS_WIRELESS_XML="$SCRIPT_DIR/config/cyclonedds_wireless.xml"

usage() {
  cat <<'EOF'
用法：
  bash integration/go2_posture.sh <status|stand|lie> [--wireless|--wired]

说明：
  status : 只读查看 Go2 当前模式、error_code、电量、电流、12 电机温度与力矩和
  stand  : 从趴卧安全起身并切入 BalanceStand (mode=1)，校验无故障后返回
  lie    : 发送 StandDown 让 Go2 趴卧卸力，校验进入卧倒态后返回
EOF
}

ACTION="${1:-}"
if [[ ! "$ACTION" =~ ^(status|stand|lie)$ ]]; then
  usage >&2
  exit 2
fi
shift

TRANSPORT="wireless"
while (( $# > 0 )); do
  case "$1" in
    --wireless)
      TRANSPORT="wireless"
      shift
      ;;
    --wired)
      TRANSPORT="wired"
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

[[ -r "$GO2_SETUP" ]] || { echo "缺少 Go2 ROS 环境脚本：$GO2_SETUP" >&2; exit 2; }
if [[ "$TRANSPORT" == "wireless" ]]; then
  [[ -r "$CYCLONEDDS_WIRELESS_XML" ]] || { echo "缺少无线 CycloneDDS 配置：$CYCLONEDDS_WIRELESS_XML" >&2; exit 2; }
fi

exec env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_PROMPT_MODIFIER -u VIRTUAL_ENV \
  /bin/bash --noprofile --norc -c '
    set -eo pipefail
    set +u
    source "$1"
    set -u
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    export ROS_DOMAIN_ID="$2"
    unset ROS_LOCALHOST_ONLY
    if [[ "$3" == "wireless" ]]; then
      export UNITREE_NET_IFACE="$4"
      export CYCLONEDDS_URI="file://$5"
    else
      export UNITREE_NET_IFACE="$6"
      unset CYCLONEDDS_URI
    fi
    exec /usr/bin/python3 - "$7" "$8" "$9" "${10}" "${11}" << "PY"
import json
import sys
import time
import rclpy
from rclpy.node import Node
from unitree_api.msg import Request
from unitree_go.msg import SportModeState, LowState

action = sys.argv[1]
max_temp_stand = int(sys.argv[2])
standup_wait = float(sys.argv[3])
balance_wait = float(sys.argv[4])
standdown_wait = float(sys.argv[5])

DAMP_API_ID = 1001
BALANCESTAND_API_ID = 1002
STOPMOVE_API_ID = 1003
STANDUP_API_ID = 1004
STANDDOWN_API_ID = 1005
NAMES = [
    "FR_hip", "FR_thigh", "FR_calf",
    "FL_hip", "FL_thigh", "FL_calf",
    "RR_hip", "RR_thigh", "RR_calf",
    "RL_hip", "RL_thigh", "RL_calf",
]

rclpy.init()
node = Node("go2_posture_cli")
pub = node.create_publisher(Request, "/api/sport/request", 10)
state = {"sport": None, "low": None}

def on_sport(msg):
    state["sport"] = msg

def on_low(msg):
    state["low"] = msg

node.create_subscription(SportModeState, "/lf/sportmodestate", on_sport, 10)
node.create_subscription(LowState, "/lf/lowstate", on_low, 10)

def spin_for(seconds):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)

def wait_feedback(timeout_s=5.0):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline and (state["sport"] is None or state["low"] is None):
        rclpy.spin_once(node, timeout_sec=0.05)
    if state["sport"] is None or state["low"] is None:
        raise RuntimeError("未收到 Go2 状态反馈（/lf/sportmodestate 或 /lf/lowstate）")

def send_api(api_id):
    req = Request()
    req.header.identity.api_id = int(api_id)
    req.parameter = "{}"
    for _ in range(3):
        pub.publish(req)
        rclpy.spin_once(node, timeout_sec=0.05)

def snapshot():
    s = state["sport"]
    l = state["low"]
    temps = {NAMES[i]: int(l.motor_state[i].temperature) for i in range(12)}
    taus = {NAMES[i]: round(float(l.motor_state[i].tau_est), 2) for i in range(12)}
    return {
        "mode": int(s.mode),
        "gait_type": int(s.gait_type),
        "error_code": int(s.error_code),
        "speed_mps": round((float(s.velocity[0]) ** 2 + float(s.velocity[1]) ** 2) ** 0.5, 3),
        "pitch_deg": round(float(s.imu_state.rpy[1]) * 57.2958, 2),
        "roll_deg": round(float(s.imu_state.rpy[0]) * 57.2958, 2),
        "soc": int(l.bms_state.soc),
        "power_v": round(float(l.power_v), 2),
        "current_A": round(float(l.bms_state.current) / 1000.0, 2),
        "max_motor_temp": max(temps.values()),
        "temps": temps,
        "taus": taus,
    }

code = 0
try:
    wait_feedback(5.0)
    before = snapshot()
    if action == "status":
        print(json.dumps(before, ensure_ascii=False, indent=2))
    elif action == "stand":
        b_err = before["error_code"]
        b_temp = before["max_motor_temp"]
        if b_err != 0:
            raise RuntimeError(f"Go2 存在错误码 error_code={b_err}，拒绝起身")
        if b_temp >= max_temp_stand:
            raise RuntimeError(
                f"电机最高温度 {b_temp}°C >= {max_temp_stand}°C，拒绝起身（请先散热）"
            )
        if before["mode"] in (5, 7):
            for stand_attempt in range(1, 4):
                cur_st = before if stand_attempt == 1 else snapshot()
                if cur_st["mode"] not in (5, 7):
                    break
                print(f"正在发送 StandUp 起身并监测 DDS 回执 (attempt={stand_attempt}/3)...", flush=True)
                send_api(STANDUP_API_ID)
                ack_deadline = time.monotonic() + 0.95
                while time.monotonic() < ack_deadline:
                    spin_for(0.10)
                    if snapshot()["mode"] not in (5, 7):
                        break
            # 经过最小起身保护窗后一旦俯仰角速度与线速度平稳即切平衡态，缩短无效等待且防久留 mode=6
            spin_for(min(1.15, standup_wait))
            settle_deadline = time.monotonic() + max(0.8, standup_wait - 1.15 + 0.9)
            while time.monotonic() < settle_deadline:
                s_cur = state["sport"]
                if abs(float(s_cur.imu_state.gyroscope[1])) <= 0.08 and abs(float(s_cur.velocity[0])) <= 0.02:
                    break
                rclpy.spin_once(node, timeout_sec=0.05)
        cur = snapshot()
        if cur["mode"] != 1:
            print("正在切入 BalanceStand (mode=1) 并发送 STOPMOVE 锁止静站...", flush=True)
            send_api(BALANCESTAND_API_ID)
            spin_for(0.5)
        # 强制连续发送 STOPMOVE(1003)，退出 gait_type=1 踏步态，锁入四足静站
        for _ in range(2):
            send_api(STOPMOVE_API_ID)
            spin_for(0.15)
        spin_for(max(0.15, balance_wait - 0.5))
        # 验证水平速度已归零且未发生自激前走；若仍在迈步则持续刹停，超时自动趴下保护
        hold_deadline = time.monotonic() + 2.5
        settled_since = None
        while time.monotonic() < hold_deadline:
            snap_chk = snapshot()
            if snap_chk["mode"] == 1 and snap_chk["speed_mps"] <= 0.03 and snap_chk["gait_type"] == 0:
                if settled_since is None:
                    settled_since = time.monotonic()
                elif time.monotonic() - settled_since >= 0.3:
                    break
            else:
                settled_since = None
                send_api(STOPMOVE_API_ID)
            spin_for(0.15)
        after = snapshot()
        print(json.dumps(after, ensure_ascii=False, indent=2))
        a_mode = after["mode"]
        a_err = after["error_code"]
        a_spd = after["speed_mps"]
        if a_mode != 1 or a_err != 0 or a_spd > 0.035:
            print("检测到起身未完全锁止静止，立即自动发送 StandDown 安全趴下保护！", file=sys.stderr, flush=True)
            send_api(STANDDOWN_API_ID)
            spin_for(2.2)
            raise RuntimeError(f"起身静止核验未通过：mode={a_mode}, error_code={a_err}, speed={a_spd}m/s（已自动趴下）")
        print("Go2 已进入健康 BalanceStand 锁止静站状态（mode=1, speed<=0.03m/s）。", flush=True)
    elif action == "lie":
        for lie_attempt in range(1, 5):
            cur = before if lie_attempt == 1 else snapshot()
            if cur["mode"] in (5, 7):
                break
            print(f"正在发送 StandDown 趴卧并监测回执 (attempt={lie_attempt}/4)...", flush=True)
            send_api(STANDDOWN_API_ID)
            wait_budget = min(1.05, standdown_wait) if lie_attempt < 4 else standdown_wait
            poll_deadline = time.monotonic() + wait_budget
            while time.monotonic() < poll_deadline:
                spin_for(0.12)
                chk = snapshot()
                if chk["mode"] in (5, 7) and chk["speed_mps"] <= 0.03:
                    spin_for(0.20)
                    break
        mid = snapshot()
        if mid["mode"] == 5 and mid["error_code"] == 0:
            print("正在发送 Damp(1001) 完全卸力贴地进入 mode=7...", flush=True)
            for damp_try in range(2):
                send_api(DAMP_API_ID)
                damp_deadline = time.monotonic() + 0.40
                while time.monotonic() < damp_deadline:
                    spin_for(0.08)
                    if snapshot()["mode"] == 7:
                        break
                if snapshot()["mode"] == 7:
                    break
        after = snapshot()
        print(json.dumps(after, ensure_ascii=False, indent=2))
        a_mode = after["mode"]
        a_err = after["error_code"]
        if a_mode not in (5, 7) or a_err != 0:
            raise RuntimeError(f"趴卧核验未通过：mode={a_mode}, error_code={a_err}")
        print(f"Go2 已安全进入趴卧卸力状态（mode={a_mode}）。", flush=True)
except Exception as exc:
    print(f"go2_posture 失败：{exc}", file=sys.stderr, flush=True)
    code = 2
finally:
    node.destroy_node()
    rclpy.shutdown()
raise SystemExit(code)
PY
  ' _ "$GO2_SETUP" "$ROS_DOMAIN" "$TRANSPORT" "$NET_IFACE_WIRELESS" "$CYCLONEDDS_WIRELESS_XML" "$NET_IFACE_WIRED" "$ACTION" "$MAX_MOTOR_TEMP_FOR_STAND" "$STANDUP_WAIT_S" "$BALANCE_WAIT_S" "$STANDDOWN_WAIT_S"

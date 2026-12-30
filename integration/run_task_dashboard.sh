#!/usr/bin/env bash
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
# shellcheck source=../scripts/load_local_env.sh
source "$REPO_ROOT/scripts/load_local_env.sh"

# ------------------------------ User settings ------------------------------
GO2_SETUP="$GO2_SETUP"
FRONT_HOST="$GO2_RGBD_HOST"
BOARD_HOST="$GO2_BOARD_HOST"
WRIST_MJPEG_URL="${GO2_WRIST_MJPEG_URL:-http://127.0.0.1:18866/stream.mjpg}"
PIPER_MONITOR_URL="${GO2_PIPER_MONITOR_URL:-http://127.0.0.1:18868/api/state}"
USE_WIRELESS_DDS=true
RL_MODE=false
if [[ "${GO2_MOTION_BACKEND:-sport}" == "rl" || "${GO2_MOTION_BACKEND:-sport}" == "RL" ]]; then
  RL_MODE=true
elif [[ -f "/tmp/go2_rl_bridge_state.json" ]]; then
  if /usr/bin/python3 -c 'import json,time; d=json.load(open("/tmp/go2_rl_bridge_state.json")); exit(0 if d.get("tel_fresh") and 0<=time.time()-float(d.get("wall_ts",0))<=3.0 else 1)' 2>/dev/null; then
    RL_MODE=true
  fi
fi
if [[ "$RL_MODE" == true ]]; then
  NET_IFACE="lo"
  ROS_DOMAIN="${GO2_RL_LOCAL_DOMAIN_ID:-10}"
else
  NET_IFACE="$GO2_WIFI_IFACE"
  ROS_DOMAIN="0"
fi
HTTP_PORT="8765"
RELAY_PORT="5606"
# ---------------------------------------------------------------------------
STATE_DIR="/tmp/go2_task_dashboard"
mkdir -p "$STATE_DIR"
action="--start"
if [[ $# -gt 0 && "$1" =~ ^--(start|open|open-once|status|stop)$ ]]; then
  action="$1"
  shift
fi
while (( $# > 0 )); do
  case "$1" in
    --host)
      [[ $# -ge 2 ]] || { echo "Missing value for --host" >&2; exit 2; }
      FRONT_HOST="$2"; shift 2 ;;
    --board)
      [[ $# -ge 2 ]] || { echo "Missing value for --board" >&2; exit 2; }
      BOARD_HOST="$2"; shift 2 ;;
    --wrist-mjpeg-url)
      [[ $# -ge 2 ]] || { echo "Missing value for --wrist-mjpeg-url" >&2; exit 2; }
      WRIST_MJPEG_URL="$2"; shift 2 ;;
    --wireless)
      USE_WIRELESS_DDS=true; shift ;;
    --wired)
      USE_WIRELESS_DDS=false; shift ;;
    --rl)
      RL_MODE=true; NET_IFACE="lo"; ROS_DOMAIN="${GO2_RL_LOCAL_DOMAIN_ID:-10}"; shift ;;
    --piper-monitor-url)
      [[ $# -ge 2 ]] || { echo "Missing value for --piper-monitor-url" >&2; exit 2; }
      PIPER_MONITOR_URL="$2"; shift 2 ;;
    *)
      echo "Usage: $0 [--start|--open|--open-once|--status|--stop] [--wireless|--wired|--rl] [--host IP] [--board USER@IP] [--wrist-mjpeg-url URL] [--piper-monitor-url URL]" >&2
      exit 2 ;;
  esac
done
pid=""
[[ ! -f "$STATE_DIR/pid" ]] || read -r pid <"$STATE_DIR/pid"
alive=false
started=false
cmdline=""
if [[ "$pid" =~ ^[0-9]+$ ]] && kill -0 "$pid" 2>/dev/null; then
  cmdline="$(tr '\0' ' ' <"/proc/$pid/cmdline")"
  if [[ "$cmdline" == *"$SCRIPT_DIR/task_dashboard.py"* ]]; then
    alive=true
  fi
fi
stop_existing() {
  if [[ "$alive" == true ]]; then
    kill -TERM "$pid"
    for _ in $(seq 1 50); do
      kill -0 "$pid" 2>/dev/null || break
      sleep .1
    done
    if kill -0 "$pid" 2>/dev/null; then
      echo "Dashboard has not stopped; do not start a second camera reader." >&2
      exit 1
    fi
    alive=false
  fi
}
case "$action" in
  --stop)
    stop_existing
    echo "Dashboard stopped. Do not stop its RGB-D relay during a running task."
    exit 0 ;;
  --status)
    echo "Dashboard running=$alive http://127.0.0.1:$HTTP_PORT log=$STATE_DIR/dashboard.log"
    exit 0 ;;
  --start|--open|--open-once) ;;
esac
expected_sig="host=${FRONT_HOST}|board=${BOARD_HOST}|wrist=${WRIST_MJPEG_URL}|piper=${PIPER_MONITOR_URL}|wireless=${USE_WIRELESS_DDS}|rl=${RL_MODE}"
current_sig=""
[[ ! -f "$STATE_DIR/config.sig" ]] || current_sig="$(cat "$STATE_DIR/config.sig")"
if [[ "$alive" == true && "$current_sig" != "$expected_sig" ]]; then
  stop_existing
fi
if [[ "$alive" != true ]]; then
  export UNITREE_NET_IFACE="$NET_IFACE" ROS_DOMAIN_ID="$ROS_DOMAIN"
  set +u
  source "$GO2_SETUP"
  if [[ -f "$SCRIPT_DIR/install/d1_gateway_interfaces/setup.bash" ]]; then
    source "$SCRIPT_DIR/install/d1_gateway_interfaces/setup.bash"
  fi
  set -u
  if [[ "$RL_MODE" == true && -r "$SCRIPT_DIR/config/cyclonedds_local_lo.xml" ]]; then
    export RMW_IMPLEMENTATION="rmw_cyclonedds_cpp"
    export UNITREE_NET_IFACE="lo"
    export ROS_DOMAIN_ID="$ROS_DOMAIN"
    export CYCLONEDDS_URI="file://$SCRIPT_DIR/config/cyclonedds_local_lo.xml"
    unset ROS_LOCALHOST_ONLY
  elif [[ "$USE_WIRELESS_DDS" == true ]]; then
    export RMW_IMPLEMENTATION="rmw_cyclonedds_cpp"
    export UNITREE_NET_IFACE="$NET_IFACE"
    export ROS_DOMAIN_ID="$ROS_DOMAIN"
    export CYCLONEDDS_URI="file://$SCRIPT_DIR/config/cyclonedds_wireless.xml"
    unset ROS_LOCALHOST_ONLY
  fi
  # Detach the persistent video owner from the launching task's process group.
  # nohup alone only ignores SIGHUP; a group cleanup can still kill the relay.
  log_dir="$SCRIPT_DIR/output/task_dashboard"
  mkdir -p "$log_dir"
  log_file="$log_dir/$(date +%Y%m%d_%H%M%S)_$$.log"
  # Preserve disconnect evidence across a PC reboot; retain the familiar link.
  ln -sfn "$log_file" "$STATE_DIR/dashboard.log"
  dash_args=(--http-port "$HTTP_PORT" --relay-port "$RELAY_PORT" --host "$FRONT_HOST" --board "$BOARD_HOST")
  if [[ -n "$WRIST_MJPEG_URL" ]]; then
    dash_args+=(--wrist-mjpeg-url "$WRIST_MJPEG_URL")
  fi
  if [[ -n "$PIPER_MONITOR_URL" ]]; then
    dash_args+=(--piper-monitor-url "$PIPER_MONITOR_URL")
  fi
  nohup setsid /usr/bin/python3 -u "$SCRIPT_DIR/task_dashboard.py" \
    "${dash_args[@]}" \
    >"$log_file" 2>&1 < /dev/null &
  pid=$!
  started=true
  printf '%s\n' "$pid" >"$STATE_DIR/pid"
  printf '%s\n' "$expected_sig" >"$STATE_DIR/config.sig"
fi
for _ in $(seq 1 30); do
  kill -0 "$pid" 2>/dev/null || break
  if curl -fsS "http://127.0.0.1:$HTTP_PORT/api/status" 2>/dev/null | \
      /usr/bin/python3 -c 'import sys,json; s=json.load(sys.stdin); sys.exit(not (s.get("read_only") and s.get("service")=="go2_task_dashboard"))' 2>/dev/null; then
    echo "Task page: http://127.0.0.1:$HTTP_PORT (persistent, read-only)"
    if [[ "$action" == --open || ( "$action" == --open-once && "$started" == true ) ]]; then
      /usr/bin/python3 -c "import webbrowser; webbrowser.open('http://127.0.0.1:$HTTP_PORT')"
    fi
    exit 0
  fi
  kill -0 "$pid" 2>/dev/null || break
  sleep 0.2
done
echo "Dashboard startup failed; refusing camera contention. See $STATE_DIR/dashboard.log" >&2
exit 1

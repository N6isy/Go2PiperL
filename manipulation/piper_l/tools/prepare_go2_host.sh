#!/usr/bin/env bash
# Host communication preparation only. No robot SDK, CAN frames or motion.
set -euo pipefail
# ---- Explicit host settings ----
CAN_INTERFACE="can0"
CAN_BITRATE="1000000"
WIRELESS_TARGET="go2-wireless.target"
# ---- Arguments ----
UTC_EPOCH=""
CONFIRM=""
CLOCK_URL=""
while [[ $# -gt 0 ]]; do
  case "$1" in
    --utc-epoch) UTC_EPOCH="$2"; shift 2 ;;
    --confirm) CONFIRM="$2"; shift 2 ;;
    --clock-url) CLOCK_URL="$2"; shift 2 ;;
    *) echo "Unknown argument: $1" >&2; exit 2 ;;
  esac
done
[[ "$EUID" == 0 && "$CONFIRM" == "NO_MOTION_HOST_PREPARE" && "$UTC_EPOCH" =~ ^[0-9]{10}$ ]] || {
  echo 'Requires sudo, --utc-epoch and --confirm NO_MOTION_HOST_PREPARE' >&2; exit 2;
}
[[ -f /opt/go2-wireless/managed-install.json ]] || { echo 'Existing wireless installation missing; no reinstall performed' >&2; exit 2; }
# Refuse a clock jump or host preparation during an arm executor/task.
if ps -eo args | grep -E '[r]un_bench_home.py|[r]un_desktop_task.py|[r]un_calibration_viewer.py|[r]un_grasp_monitor.py|[g]o2_orin_rgbd_streamer' >/dev/null; then
  echo 'PiPER task/camera/monitor is running; stop this project before host clock/CAN preparation. No host changes performed.' >&2; exit 2
fi
echo '[1/4] Bootstrap host UTC from the developer computer; do not claim NTP acceptance'
date -u -s "@$UTC_EPOCH"
timedatectl set-ntp true
echo '[2/4] Restore existing wireless services and saved connection'
if [[ -n "$(nmcli -g ipv4.routes connection show go2-trash-5g 2>/dev/null || true)" ]]; then
  echo '  Cleaning conflicting static ipv4.routes on go2-trash-5g so managed routing_lease owns host routes...'
  nmcli connection modify go2-trash-5g ipv4.routes "" || true
fi
ip route del 192.168.123.111/32 dev wlan0 proto static 2>/dev/null || true
ip route del 192.168.123.120/32 dev wlan0 proto static 2>/dev/null || true
systemctl reset-failed go2-wireless-ccm.service go2-wireless-link.service go2-wireless-board-routing.service go2-wireless-discovery.service
systemctl start "$WIRELESS_TARGET"
if [[ -n "$CLOCK_URL" ]]; then
  /usr/bin/python3 - "$CLOCK_URL" "$UTC_EPOCH" <<'PY'
import json,subprocess,sys,time,urllib.request
from urllib.parse import urlparse
url=urlparse(sys.argv[1])
if url.scheme!='http' or url.hostname!='127.0.0.1' or url.port!=18869:raise RuntimeError('SSH loopback clock endpoint required')
start=time.monotonic()
with urllib.request.urlopen(sys.argv[1],timeout=2) as response:stamp=float(json.load(response)['utc_s'])
rtt=time.monotonic()-start
if rtt>1 or abs(stamp-int(sys.argv[2]))>1200:raise RuntimeError('clock response outside bounded preparation session')
subprocess.run(['date','-u','-s','@'+str(stamp+rtt/2)],check=True)
print('SSH_CLOCK_BOOTSTRAP rtt_s='+str(rtt)+'; independent startup offset check still required')
PY
fi
echo '[3/4] Prepare CAN network interface; no CAN frames or enable commands'
if ip -j link show "$CAN_INTERFACE" | /usr/bin/python3 -c 'import sys,json;sys.exit(0 if "UP" in json.load(sys.stdin)[0]["flags"] else 1)'; then
  ip -details link show "$CAN_INTERFACE" | grep -q "bitrate $CAN_BITRATE " || { echo 'CAN already up with unexpected bitrate; refusing to interrupt it' >&2; exit 2; }
  ip link set "$CAN_INTERFACE" down
fi
ip link set "$CAN_INTERFACE" type can bitrate "$CAN_BITRATE"
ip link set "$CAN_INTERFACE" up
echo '[4/4] Actual state (time synchronization may still be pending)'
ip -brief address show wlan0
ip -details link show "$CAN_INTERFACE"
timedatectl status
echo 'HOST_PREPARED: no arm enable/reset/gripper/motion and no Go2 motion sent'

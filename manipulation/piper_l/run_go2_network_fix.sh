#!/usr/bin/env bash
set -euo pipefail
# ---- One-time repair of the verified 2026-11-17 installed routing version ----
BOARD="lzq@192.168.123.18"
HOST_KEY_ALIAS="192.168.123.18"
LAPTOP_INTERFACE="wlp4s0"
WIRELESS_BOARD_IP="192.168.123.117"
OLD_SHA="83b58b2dea2ddcc4060e3a2ecf3e3c15ef1dd5d9577272a5aeee529ac825400c"
NEW_SHA="df29e466d7b5de8b3ea265b95311cb4d29b8be19d882de5a4652762938252e81"
# Keep the existing wired recovery uplink connected during this update.
echo '板端修复：输入板端 lzq 的 sudo 密码；只更新已有路由服务的 ARP 设置。'
ssh -t -o BatchMode=yes -o StrictHostKeyChecking=yes -o "HostKeyAlias=$HOST_KEY_ALIAS" "$BOARD" \
  "sudo /usr/bin/python3 /tmp/piper_l_arp_fix/apply_go2_arp_fix.py --candidate /tmp/piper_l_arp_fix/routing_lease.py --old-sha256 $OLD_SHA --new-sha256 $NEW_SHA"
echo '开发机清除该板端的旧 MAC 缓存：如提示密码，输入开发机 liuzeqi 的 sudo 密码。'
if ip neigh show "$WIRELESS_BOARD_IP" dev "$LAPTOP_INTERFACE" | grep -q .; then
  sudo ip neigh del "$WIRELESS_BOARD_IP" dev "$LAPTOP_INTERFACE"
fi
ping -c 2 -W 2 "$WIRELESS_BOARD_IP"
ip neigh show "$WIRELESS_BOARD_IP" dev "$LAPTOP_INTERFACE"
echo '网络修复已应用；没有使能、复位或移动机器人。'

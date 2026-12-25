#!/usr/bin/env bash
# 为板端 go2-wireless-link.service 安装标准 systemd drop-in 扫描重连加固，并立即拉起 go2-wireless.target。
set -euo pipefail

LINK_UNIT="go2-wireless-link.service"
TARGET="go2-wireless.target"
DROP_IN="/etc/systemd/system/${LINK_UNIT}.d/20-retry.conf"

if [[ "$EUID" -ne 0 ]]; then
  echo "请使用 sudo 运行本脚本。" >&2
  exit 2
fi
if [[ "$(systemctl show "$LINK_UNIT" --property=FragmentPath --value)" != "/etc/systemd/system/$LINK_UNIT" ]]; then
  echo "未找到预期的 $LINK_UNIT，拒绝修改。" >&2
  exit 2
fi

install -d -m 0755 /opt/go2-wireless-backups
backup="$(mktemp -d /opt/go2-wireless-backups/link-retry.XXXXXX)"
if [[ -e "$DROP_IN" ]]; then
  cp -p -- "$DROP_IN" "$backup/20-retry.conf"
fi

install -d -m 0755 -- "$(dirname -- "$DROP_IN")"
cat >"$DROP_IN" <<'EOF'
[Service]
TimeoutStartSec=120
ExecStart=
ExecStart=/bin/bash -c 'for i in 1 2 3 4 5; do /usr/bin/nmcli device wifi rescan ifname wlan0 >/dev/null 2>&1 || true; sleep 2; if /usr/bin/nmcli --wait 20 connection up go2-trash-5g; then exit 0; fi; sleep 3; done; exit 1'
EOF
chmod 0644 "$DROP_IN"

systemctl daemon-reload
echo "WIRELESS_LINK_RETRY_INSTALLED drop_in=$DROP_IN backup=$backup"

systemctl reset-failed go2-wireless-ccm.service go2-wireless-link.service go2-wireless-board-routing.service go2-wireless-discovery.service 2>/dev/null || true
systemctl start "$TARGET"

echo "--- WIRELESS STATUS ---"
systemctl is-active go2-wireless-ccm.service go2-wireless-link.service go2-wireless-board-routing.service go2-wireless-discovery.service "$TARGET" || true
ip -brief -4 address show wlan0

#!/usr/bin/env bash
# Update only the managed CCM boot wait while using the wired recovery path.
set -euo pipefail
WIRELESS_ROOT="/opt/go2-wireless"
CCM_UNIT="go2-wireless-ccm.service"
TARGET="go2-wireless.target"
DROP_IN="/etc/systemd/system/$CCM_UNIT.d/60-wlan-enumeration.conf"
SOURCE_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

[[ "$EUID" == 0 && "${1:-}" == WIRED_RECOVERY_PRESENT ]]
[[ -f "$WIRELESS_ROOT/managed-install.json" && -f "$WIRELESS_ROOT/boot_ccm.py" ]]
[[ "$(systemctl show "$CCM_UNIT" --property=FragmentPath --value)" == "/etc/systemd/system/$CCM_UNIT" ]]
systemctl is-enabled --quiet "$TARGET"
if systemctl is-active --quiet "$TARGET"; then
  echo '无线服务已运行。本次仅安装下次开机配置。'
fi
journalctl -b -u "$CCM_UNIT" --no-pager -n 18
install -d -m 0755 /opt/go2-wireless-backups
backup="$(mktemp -d /opt/go2-wireless-backups/boot-wait.XXXXXX)"
cp -p -- "$WIRELESS_ROOT/boot_ccm.py" "$backup/boot_ccm.py"
if [[ -e "$DROP_IN" ]]; then cp -p -- "$DROP_IN" "$backup/60-wlan-enumeration.conf"; fi
install -d -- "$(dirname -- "$DROP_IN")"
install -m 0644 -- "$SOURCE_DIR/boot_ccm.py" "$WIRELESS_ROOT/boot_ccm.py"
printf '[Service]\nTimeoutStartSec=150\n' > "$DROP_IN"
systemctl daemon-reload
printf 'WIRELESS_BOOT_WAIT_INSTALLED backup=%s\n' "$backup"
if ! systemctl is-active --quiet "$TARGET"; then
  systemctl reset-failed "$CCM_UNIT" go2-wireless-link.service go2-wireless-board-routing.service go2-wireless-discovery.service
  systemctl start "$TARGET"
fi
systemctl show "$CCM_UNIT" -p Result -p TimeoutStartUSec
ip -brief -4 address show wlan0

#!/usr/bin/env bash
set -euo pipefail
# User-editable settings: board setup uses the original Ethernet recovery path.
BOARD_WIRED_HOST="lzq@192.168.123.18"
BOARD_STAGE="/home/lzq/go2_wireless_staging_20261111"
BOARD_MODULES="/tmp/go2_ccm_cpu_priority_20261111"
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WIFI="$ROOT/hardware/wifi"
case "${1:-}" in
  board)
    ssh -o BatchMode=yes -o ConnectTimeout=5 "$BOARD_WIRED_HOST" "mkdir -p '$BOARD_STAGE'"
    scp "$WIFI/"{routing_lease.py,spdp_discovery_relay.py,boot_ccm.py,install_runtime.py,uninstall_runtime.py,update_runtime.py,routing.json} "$BOARD_WIRED_HOST:$BOARD_STAGE/"
    exec ssh -tt "$BOARD_WIRED_HOST" "sudo python3 '$BOARD_STAGE/install_runtime.py' --role board --config '$BOARD_STAGE/routing.json' --modules '$BOARD_MODULES' --apply --confirm INSTALL_WIFI_COMPAT"
    ;;
  laptop)
    exec sudo python3 "$WIFI/install_runtime.py" --role laptop --config "$WIFI/routing.json" --apply --confirm INSTALL_WIFI_COMPAT
    ;;
  *) printf '%s\n' 'One-time setup, after review; keep Ethernet connected and robot stationary.' \
       'bash run_wireless_setup.sh board' 'bash run_wireless_setup.sh laptop' \
       'Board setup saves Wi-Fi credentials through nmcli and enables communication-only boot services.' \
       'Does not start navigation, D1 or motion. Reboot acceptance is still required.' ;;
esac

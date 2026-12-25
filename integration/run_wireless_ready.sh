#!/usr/bin/env bash
set -euo pipefail
# User-editable settings
BOARD_HOST="lzq@192.168.123.117"
HOST_KEY_ALIAS="192.168.123.18"
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ACTION="${1:-check}"
if [[ $# -gt 0 ]]; then shift; fi
while [[ $# -gt 0 ]]; do
  case "$1" in
    --board-host) BOARD_HOST="$2"; shift 2 ;;
    --host-key-alias) HOST_KEY_ALIAS="$2"; shift 2 ;;
    *) printf 'Unknown wireless option: %s\n' "$1" >&2; exit 2 ;;
  esac
done
preflight() {
  bash "$ROOT/run_wireless_preflight.sh" --board-host "$BOARD_HOST" --host-key-alias "$HOST_KEY_ALIAS"
}
case "$ACTION" in
  prepare)
    # Existing network units only. Strict LiDAR diagnostics remain separate
    # from basic communication preparation; never mask a diagnostic exit code.
    preflight
    if ! systemctl is-active --quiet go2-wireless-laptop-routing.service; then
      sudo -n systemctl start go2-wireless-laptop-routing.service
    fi
    ssh -o BatchMode=yes -o StrictHostKeyChecking=yes -o ConnectTimeout=5 -o "HostKeyAlias=$HOST_KEY_ALIAS" "$BOARD_HOST" \
      'systemctl is-active go2-wireless-board-routing.service go2-wireless-discovery.service'
    printf '%s\n' 'Communication prepared. No cameras, navigation, D1, PiPER or motion started; sensor diagnostics remain separate.'
    ;;
  start)
    sudo systemctl start go2-wireless-laptop-routing.service
    ssh -o BatchMode=yes -o ConnectTimeout=5 -o "HostKeyAlias=$HOST_KEY_ALIAS" "$BOARD_HOST" \
      'systemctl is-active go2-wireless-board-routing.service go2-wireless-discovery.service'
    preflight
    bash "$ROOT/run_wireless_sensor_check.sh"
    printf '%s\n' 'Wireless sensor checks passed. No motion started; localization/camera/task checks are separate.'
    ;;
  stop)
    exec sudo systemctl stop go2-wireless-laptop-routing.service
    ;;
  check)
    preflight
    exec bash "$ROOT/run_wireless_sensor_check.sh"
    ;;
  *) printf '%s\n' 'Usage: bash run_wireless_ready.sh prepare|start|check|stop [--board-host HOST] [--host-key-alias ALIAS]'; exit 2 ;;
esac

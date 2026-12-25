#!/usr/bin/env bash
set -euo pipefail
# ------------------------------ User settings ------------------------------
BOARD_HOST="lzq@192.168.123.117"
HOST_KEY_ALIAS="192.168.123.18"
LAPTOP_INTERFACE="wlp4s0"
# DHCP address above must match the latest verified board wireless address.
# ---------------------------------------------------------------------------
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
exec python3 "$SCRIPT_DIR/wireless_preflight.py" --board-host "$BOARD_HOST" \
  --host-key-alias "$HOST_KEY_ALIAS" --laptop-interface "$LAPTOP_INTERFACE" "$@"

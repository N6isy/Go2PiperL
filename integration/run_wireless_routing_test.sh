#!/usr/bin/env bash
# Temporary static communication validation. No robot commands.
set -euo pipefail
# User-editable settings
BOARD_HOST="lzq@192.168.123.117"
HOST_KEY_ALIAS="192.168.123.18"
LEASE_SECONDS=1800

ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
CONFIG="$ROOT/hardware/wifi/routing.json"
SCRIPT="$ROOT/hardware/wifi/routing_lease.py"
case "${1:-}" in
  board)
    scp -o BatchMode=yes -o ConnectTimeout=5 -o "HostKeyAlias=$HOST_KEY_ALIAS" "$SCRIPT" "$BOARD_HOST:/tmp/go2_routing_lease_20261111.py"
    scp -o BatchMode=yes -o ConnectTimeout=5 -o "HostKeyAlias=$HOST_KEY_ALIAS" "$CONFIG" "$BOARD_HOST:/tmp/go2_routing_20261111.json"
    exec ssh -tt -o ConnectTimeout=5 -o "HostKeyAlias=$HOST_KEY_ALIAS" "$BOARD_HOST" "sudo python3 /tmp/go2_routing_lease_20261111.py --config /tmp/go2_routing_20261111.json --role board --seconds $LEASE_SECONDS --apply --confirm STATIC_NETWORK_ONLY"
    ;;
  laptop)
    exec sudo python3 "$SCRIPT" --config "$CONFIG" --role laptop --seconds "$LEASE_SECONDS" --apply --confirm STATIC_NETWORK_ONLY
    ;;
  *)
    printf '%s\n' 'Static wireless test only; no motion. Keep both terminals open.' \
      'Terminal 1: bash run_wireless_routing_test.sh board' \
      'Terminal 2: bash run_wireless_routing_test.sh laptop' \
      'Enter sudo passwords in the corresponding terminal, never in chat.' \
      'Both must show ROUTING_LEASE_READY. Ctrl+C or 30-minute expiry rolls back owned entries.'
    ;;
esac

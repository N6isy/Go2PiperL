#!/usr/bin/env bash
# The default requests planning only. This script does not start/restart D1.
set -eo pipefail
BOARD_HOST="lzq@192.168.123.18"
D1_DDS_INTERFACE="eth0"
D1_DDS_DOMAIN="0"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
for argument in "$@"; do
  [[ "$argument" =~ ^[A-Za-z0-9_.=-]+$ ]] || { echo 'Invalid demo argument' >&2; exit 2; }
done
exec ssh -o BatchMode=yes -o ConnectTimeout=5 "$BOARD_HOST" \
  "docker exec -i unitree-d1-manipulation-arm64 /usr/local/bin/d1-docker-entrypoint python3 - --dds-interface $D1_DDS_INTERFACE --dds-domain $D1_DDS_DOMAIN $*" \
  < "$SCRIPT_DIR/d1_fixed_wrist_demo.py"

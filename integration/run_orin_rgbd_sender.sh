#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
echo "Compatibility entry: use integration/orin/run_rgbd_streamer.sh." >&2
exec "$SCRIPT_DIR/orin/run_rgbd_streamer.sh" "$@"

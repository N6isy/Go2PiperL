#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
echo "Compatibility entry: use ./run_trash_collection_live.sh for new work." >&2
exec "$SCRIPT_DIR/run_trash_collection_live.sh" "$@"

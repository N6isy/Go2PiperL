#!/usr/bin/env bash
set -euo pipefail
# ---- User-editable settings ----
SYSTEM_PYTHON="/usr/bin/python3"
CONFIG_FILE="config/go2_runtime.json"
# ---- Use a short command; sudo password is entered only in the user's TTY ----
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec "$SYSTEM_PYTHON" "$SCRIPT_DIR/tools/prepare_go2_system.py" --config "$SCRIPT_DIR/$CONFIG_FILE" "$@"

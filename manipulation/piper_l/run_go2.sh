#!/usr/bin/env bash
set -euo pipefail
# ---- User-editable settings: no installs or Wi-Fi profile changes ----
SYSTEM_PYTHON="/usr/bin/python3"
CONFIG_FILE="config/go2_runtime.json"
# ---- Internal paths ----
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"
exec "$SYSTEM_PYTHON" tools/run_go2_project.py --config "$CONFIG_FILE" "$@"

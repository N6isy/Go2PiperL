#!/usr/bin/env bash
set -euo pipefail
# ---- User-editable settings ----
DEFAULT_COMMAND="demo"
# ---- Internal paths; no ROS/CAN services are started ----
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PERCEPTION_SOURCE="$SCRIPT_DIR/../src/d1_manipulation/python"
export PYTHONPATH="$SCRIPT_DIR:$PERCEPTION_SOURCE${PYTHONPATH:+:$PYTHONPATH}"
if [[ $# -eq 0 ]]; then
  set -- "$DEFAULT_COMMAND"
fi
exec python3 -m piper_l_task.cli "$@"

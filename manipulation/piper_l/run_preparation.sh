#!/usr/bin/env bash
set -euo pipefail
# ---- User-editable settings ----
DEFAULT_COMMAND="selfcheck"
# ---- Internal explicit module dependencies; no robot services ----
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PERCEPTION_SOURCE="$SCRIPT_DIR/../src/d1_manipulation/python"
SCENE_SOURCE="$SCRIPT_DIR/../simulation/d1_mujoco_sim/src"
export PYTHONPATH="$SCRIPT_DIR:$PERCEPTION_SOURCE:$SCENE_SOURCE${PYTHONPATH:+:$PYTHONPATH}"
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
if [[ $# -eq 0 ]]; then
  set -- "$DEFAULT_COMMAND"
fi
exec python3 -m piper_l_task.preparation "$@"

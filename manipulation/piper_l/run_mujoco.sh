#!/usr/bin/env bash
set -euo pipefail
# ---- User-editable settings: offline MuJoCo, no robot middleware ----
DEFAULT_CLASS="yellow_cube"
# ---- Use the caller's active Python, do not alter/install environments ----
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OLD_SCENE_SOURCE="$SCRIPT_DIR/../simulation/d1_mujoco_sim/src"
export PYTHONPATH="$SCRIPT_DIR:$OLD_SCENE_SOURCE${PYTHONPATH:+:$PYTHONPATH}"
python3 -c 'import mujoco, numpy, yaml' || {
  echo 'Activate a Python environment with MuJoCo 3.11+, NumPy and PyYAML; no auto-install is performed.' >&2
  exit 2
}
if [[ $# -eq 0 ]]; then
  set -- --class-name "$DEFAULT_CLASS"
fi
exec python3 -m piper_l_task.physics_demo "$@"

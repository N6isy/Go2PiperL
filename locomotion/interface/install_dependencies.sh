#!/usr/bin/env bash
set -euo pipefail

# Use the Python executable from the caller's active shell environment.
PYTHON_BIN="python"

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
DEPS_DIR="${SCRIPT_DIR}/runtime/.python_deps"

"${PYTHON_BIN}" -c 'import sys; assert sys.version_info[:2] == (3, 10), "Go2 runtime 需要 CPython 3.10"'
"${PYTHON_BIN}" -m pip install --upgrade --target "${DEPS_DIR}" \
    -r "${SCRIPT_DIR}/runtime/requirements.txt"
"${PYTHON_BIN}" "${SCRIPT_DIR}/runtime/sim2real/dependency_check.py"

echo "依赖检查通过。运行 MuJoCo 门禁："
echo "  ${PYTHON_BIN} ${SCRIPT_DIR}/runtime/run_sim2sim_gate.py"

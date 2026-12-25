#!/usr/bin/env bash
set -euo pipefail
# 可编辑启动设置
VISION_PYTHON="/home/liuzeqi/miniconda3/envs/isaaclab/bin/python"
MONITOR_PORT="8768"
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
exec "$VISION_PYTHON" tools/run_grasp_monitor.py --port "$MONITOR_PORT"

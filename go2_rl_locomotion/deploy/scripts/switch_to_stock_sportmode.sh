#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
export LD_LIBRARY_PATH="$ROOT/third_party/lib:${LD_LIBRARY_PATH:-}"
export CYCLONEDDS_URI="file://$ROOT/config/cyclonedds_go2_wired.xml"
if pgrep -x go2_rl_ctrl >/dev/null 2>&1; then
  echo "[ROLLBACK] 检测到 go2_rl_ctrl 正在运行，先发送 SIGTERM 触发安全缓趴退出..."
  pkill -TERM -x go2_rl_ctrl || true
  sleep 3
fi
"$ROOT/build/go2_mode_switch" eth0 select-normal
echo "[ROLLBACK] 已恢复 Go2 原厂 SportMode (normal)，旧三物任务脚本可直接复用。"

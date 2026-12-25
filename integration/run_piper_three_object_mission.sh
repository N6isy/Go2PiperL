#!/usr/bin/env bash
set -euo pipefail

# 无线 Go2 + PiPER-L 三物巡检全流程一键入口：
# 起点站立 -> 原地360°优先扫描(未见则框内Nav2巡检) -> 先见先锁 -> 正面50Hz精停至黄金抓取位(0.43m)
# -> 趴下正抓(PICK_LIFT_CARRY_HELD) -> 起身返篮精停(~0.19m) -> 趴下前伸30cm开爪投放 -> 循环直到三样全部完成。

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
GO2_SETUP="/home/liuzeqi/EAI/go2/go2_ros2_nav/setup_go2_nav.sh"
CYCLONEDDS_WIRELESS_XML="$SCRIPT_DIR/config/cyclonedds_wireless.xml"

if [[ "${1:-}" != "--execute" || "${2:-}" != "--confirm" || "${3:-}" != "PIPER_THREE_OBJECT_MISSION" ]]; then
  cat >&2 <<'EOF'
用法：
  bash integration/run_piper_three_object_mission.sh \
    --execute --confirm PIPER_THREE_OBJECT_MISSION \
    [--classes yellow_cube,zucchini,bowl] \
    [--final-body-x 0.430] \
    [--backoff-after-drop-m 0.35]

前提：
  1. 已启动 lab_full_v1 纯定位（front_basket_localization.launch.py）且定位对齐；
  2. 如需精修地图障碍与绘制巡检框，先运行：
     python3 integration/edit_lab_map_and_patrol.py
EOF
  exit 2
fi

[[ -r "$GO2_SETUP" ]] || { echo "缺少 Go2 ROS 环境脚本: $GO2_SETUP" >&2; exit 2; }

exec 9>"$SCRIPT_DIR/.piper_three_object_mission.lock"
if ! flock -n 9; then
  echo "已有另一个三物巡检任务正在运行，拒绝重复启动！" >&2
  exit 2
fi

export UNITREE_NET_IFACE="wlp4s0"
export ROS_DOMAIN_ID="0"
export GO2_RGBD_HOST="${GO2_RGBD_HOST:-192.168.123.117}"
export GO2_BOARD_HOST="${GO2_BOARD_HOST:-lzq@192.168.123.117}"
if [[ -r "$CYCLONEDDS_WIRELESS_XML" ]]; then
  export CYCLONEDDS_URI="${CYCLONEDDS_URI:-file://$CYCLONEDDS_WIRELESS_XML}"
fi

exec env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_PROMPT_MODIFIER -u VIRTUAL_ENV \
  /usr/bin/python3 -u "$SCRIPT_DIR/piper_three_object_mission.py" "$@"

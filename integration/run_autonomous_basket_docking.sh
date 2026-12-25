#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
export UNITREE_NET_IFACE="${UNITREE_NET_IFACE:-wlp4s0}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"

set +u
source /home/liuzeqi/EAI/go2/go2_ros2_nav/setup_go2_nav.sh
set -u

cd "$SCRIPT_DIR"
export PYTHONPATH="$PROJECT_ROOT:$SCRIPT_DIR${PYTHONPATH:+:$PYTHONPATH}"
exec /usr/bin/python3 autonomous_basket_docking.py "$@"

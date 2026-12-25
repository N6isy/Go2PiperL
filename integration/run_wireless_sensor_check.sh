#!/usr/bin/env bash
set -eo pipefail
# User-editable settings
NAV_SETUP="/home/liuzeqi/EAI/go2/go2_ros2_nav/setup_go2_nav.sh"
ROS_DOMAIN=0
NET_IFACE="wlp4s0"
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$NAV_SETUP"
# Set AFTER vendor setup, which otherwise replaces CYCLONEDDS_URI.
export ROS_DOMAIN_ID="$ROS_DOMAIN" UNITREE_NET_IFACE="$NET_IFACE"
export CYCLONEDDS_URI="file://$ROOT/config/cyclonedds_wireless.xml"
exec /usr/bin/python3 "$ROOT/hardware/wifi/dds_sensor_probe.py" "$@"

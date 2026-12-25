#!/usr/bin/env bash
set -euo pipefail
# ---- User-editable wrist camera settings ----
ROS_SETUP="/opt/ros/humble/setup.bash"
CAMERA_SERIAL="233622079350"
ROS_DOMAIN="52"
COLOR_PROFILE="1280,720,30"
DEPTH_PROFILE="848,480,30"
# ---- Camera only: no arm driver ----
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
set +u
source "$ROS_SETUP"
set -u
export ROS_DOMAIN_ID="$ROS_DOMAIN" ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE
export ROS_LOG_DIR="$SCRIPT_DIR/output/ros_camera_logs"
exec ros2 launch realsense2_camera rs_launch.py \
  camera_namespace:=piper_l camera_name:=piper_l_camera \
  "serial_no:='$CAMERA_SERIAL'" \
  "rgb_camera.color_profile:=$COLOR_PROFILE" \
  "depth_module.depth_profile:=$DEPTH_PROFILE" \
  enable_color:=true enable_depth:=true enable_sync:=true align_depth.enable:=true \
  enable_infra1:=false enable_infra2:=false enable_gyro:=false enable_accel:=false \
  pointcloud.enable:=false initial_reset:=false

# 真机腕部相机接线与配置记录

## 当前拓扑

相机机械安装在机械臂腕部，USB 数据线连接开发机。本机运行
`realsense2_camera`、D1 manipulation、MoveIt 和任务 Action。

当前检测到的 D435I 序列号为 `233622079350`，固件为 `5.17.3.10`。
相机只协商到 USB 2.1，因此本机覆盖配置暂时使用 RGB/Depth
`640x480x6`。这是受限调试配置，不是最终验收配置。

相机换到 USB 3.x 数据线和主机接口后，应恢复上游 15 Hz 配置并重新运行：

```bash
cd /home/liuzeqi/EAI/main/Go2_Codebase/manipulation
./deploy/configure_d1_manipulation.sh --validate
```

## 真机动作前检查

实时 `CameraInfo` 可以提供相机内参，但如果相机或支架位置发生变化，必须重新
验证 `Link6 -> wrist_camera_link` 手眼外参。型号相同不代表外参仍然有效。

相机节点应发布：

- `/wrist_camera/color/image_raw`
- `/wrist_camera/color/camera_info`
- `/wrist_camera/aligned_depth_to_color/image_raw`
- `/wrist_camera/aligned_depth_to_color/camera_info`
- `/wrist_camera/imu`

只读检查命令：

```bash
export ROS_DOMAIN_ID=31
ros2 topic list | grep '^/wrist_camera/'
ros2 topic hz /wrist_camera/color/image_raw
ros2 topic hz /wrist_camera/aligned_depth_to_color/image_raw
ros2 topic echo --once /wrist_camera/color/camera_info
ros2 topic echo --once /wrist_camera/imu
```

只有相机持续取流、IMU、手眼外参、机械臂反馈和 motionless preflight 全部通过
后，才进入真机动作阶段。

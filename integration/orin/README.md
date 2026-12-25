# Go2 Orin RGB-D 采集端

本目录的程序使用 Orin 已安装的 `librealsense2` 同步采集 D435i 彩色和深度图，将深度
对齐到彩色坐标系，再通过 TCP 5601 发送给笔记本。它不包含 ROS 控制、Unitree SDK
调用或机器人运动命令。

复制并编译：

```bash
scp -r integration/orin lzq@192.168.123.18:~/go2_rgbd_bridge
ssh lzq@192.168.123.18
cd ~/go2_rgbd_bridge/orin
chmod +x build_rgbd_streamer.sh run_rgbd_streamer.sh
./build_rgbd_streamer.sh
```

启动：

```bash
./run_rgbd_streamer.sh
```

看到 `Waiting for laptop connection...` 表示发送端正常等待笔记本。若设备被占用，先停止
旧的 `gst-launch-1.0`、RealSense Viewer 或其他访问 `/dev/video*` 的进程。

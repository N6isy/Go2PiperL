# Go2 视觉捡垃圾阶段成果复现手册

本文面向第一次拿到项目的同学，目标是复现截至 2026-09-13 的实机集成阶段：Go2
不使用地图，在机载 D435i 画面中旋转寻找垃圾，自动选择目标、转向并接近；目标进入近场
后保持平移停止并完成居中，连续稳定 3 秒后前进 `0.20 m`，再综合雷达扫掠空间与相机
近场余量选择一侧原地转约 97°；转身完成后横移 `0.17 m`，再沿新机身正前方前进
`0.10 m`，然后卧倒等待机械臂抓取。
机械臂确认抓稳并进入 CARRY 后，Go2 才起身并停车等待投放导航。

当前机械臂通过 `/arm/task_status` 与 Go2 网关握手。真机运动仍使用 Unitree Sport API
作为过渡执行端，后续应替换成师兄提供的新 policy 控制脚本。

已经完成环境和标定、准备直接进行联合真机操作时，优先阅读
[`INTEGRATED_REAL_ROBOT_OPERATOR_GUIDE_CN.md`](INTEGRATED_REAL_ROBOT_OPERATOR_GUIDE_CN.md)。
需要在新 Chat 对话中继续排错时，可复制
[`CHAT_HANDOFF_PROMPT_CN.md`](CHAT_HANDOFF_PROMPT_CN.md) 中的背景提示词。

## 1. 系统组成

| 设备/软件 | 当前配置 |
| --- | --- |
| 机器狗 | Unitree Go2，机载 NVIDIA Orin，Ubuntu 20.04 aarch64 |
| 主相机 | Intel RealSense D435i，通过机器狗 Type-C 接入 Orin |
| 笔记本 | 同时运行视觉推理和 ROS 2 控制网关 |
| 网络 | Orin `192.168.123.18`，笔记本 `192.168.123.110` |
| 视觉模型 | `vision/weights/best.pt`，YOLO 实例分割 |
| 视觉环境 | Conda 环境 `isaaclab` |
| 控制环境 | ROS 2 Humble 系统 Python 3.10，已有 `go2_ros2_nav` 环境脚本 |

数据链路：

```text
D435i --USB--> Orin --TCP 5601/RGB-D--> 笔记本视觉程序
笔记本视觉程序 --UDP 5602/任务命令--> 本机 ROS 2 网关
ROS 2 网关 --/api/sport/request--> Go2
Go2 --/sportmodestate--> ROS 2 网关（里程计与姿态确认）
机械臂 --/arm/task_status--> ROS 2 网关（抓取状态与载荷确认）
```

TCP 5601 只传相机帧；UDP 5602 只在笔记本回环地址 `127.0.0.1` 上传递受监督命令。

## 2. 获取代码并检查文件

```bash
cd ~/EAI
git clone https://github.com/Byter-s/Go2_Codebase.git
cd Go2_Codebase
test -f vision/weights/best.pt
test -f integration/trash_collection_pipeline.py
test -f integration/go2_sport_task_gateway.py
```

如果团队通过压缩包或共享目录交付代码，直接进入 `Go2_Codebase`，后两步检查相同。本文
不要求把实验输出或本地修改上传到 GitHub。

## 3. 相机安装与外参

参考点为 D435i 彩色/深度成像模组的光学中心近似位置；机身参考点采用上机壳选定并保持
不变的机体坐标原点。当前实测并写入程序的参数为：

- 相机相对机体向前：`camera_x = 0.179 m`；
- 相机相对机体向左：`camera_y = -0.009 m`（即向右约 0.9 cm）；
- 相机离地/机体定义高度：`camera_z = 0.420 m`；
- 相机光轴下俯：`25°`；
- 相机比机器狗最前端额外向前约 `1.5 cm`。

安装后应固定支架，不要在标定和实测之间改变俯角。界面中的 `Z` 是目标沿相机光轴的
距离，`R` 是相机到目标的三维直线距离；用于接近控制的是经安装角和偏移修正后的
`Fcam/Bx`。当前用约 0.58 m 和 0.70 m 的尺量位置完成过核对。

## 4. 准备笔记本环境

视觉终端：

```bash
cd /home/liuzeqi/EAI/main/Go2_Codebase
conda activate isaaclab
python -c "import cv2, numpy, torch, ultralytics, yaml; print('vision ok')"
```

若是全新环境，再安装视觉依赖：

```bash
python -m pip install -r vision/requirements.txt
```

ROS 2 控制终端必须使用系统 Python，不能让 Conda 的 Python 3.11 导入 Humble 的
Python 3.10 扩展：

```bash
cd /home/liuzeqi/EAI/go2
export ROS_DOMAIN_ID=0
source go2_ros2_nav/setup_go2_nav.sh
/usr/bin/python3 -c "import rclpy, unitree_api, unitree_go; print('ROS control ok')"
```

## 5. 部署 Orin RGB-D 采集端

先确认网络和相机：

```bash
ping -c 3 192.168.123.18
ssh lzq@192.168.123.18
lsusb | grep -i -E 'intel|realsense|8086'
ls -l /dev/video*
```

期望看到 D435i 设备 ID `8086:0b3a`。把规范化后的 Orin 目录复制过去：

```bash
cd /home/liuzeqi/EAI/main/Go2_Codebase
scp -r integration/orin lzq@192.168.123.18:~/go2_rgbd_bridge
```

在 Orin 上确认已有库并编译：

```bash
ssh lzq@192.168.123.18
dpkg -l | grep -i librealsense
cd ~/go2_rgbd_bridge/orin
chmod +x build_rgbd_streamer.sh run_rgbd_streamer.sh
./build_rgbd_streamer.sh
```

编译时来自 librealsense 2.50 头文件的 deprecated-copy/sign-compare 警告不影响生成可执行
文件；没有出现 `error:` 且目录中存在 `go2_orin_rgbd_streamer` 即为成功。

## 6. 启动 Orin 数据流

每次实验首先在 Orin 终端运行：

```bash
cd ~/go2_rgbd_bridge/orin
./run_rgbd_streamer.sh
```

两台同型号 D435i 同时连接时，先启动按序列号绑定腕部相机的 D1 控制栈，再启动本发送器，
并在笔记本无运动验证界面确认发送内容确实来自前相机。当前发送器没有序列号选择参数，
不能只看 `/dev/video*` 编号判断相机身份。

正常输出包括：

```text
Go2 aligned RGB-D sender ready
capture=640x480 @ 15 FPS
network_rate=5 FPS (send every 3 frames)
Waiting for laptop connection...
```

若提示设备忙，停止此前的 `gst-launch-1.0`、RealSense 或其他相机进程后重试。当前 USB
链路显示为 480 Mbit/s（USB 2.0）可以完成当前低帧率测试，但正式部署建议更换可靠的
USB 3.x 数据线和接口。

## 7. 先做无运动 RGB-D 验证

笔记本视觉终端运行：

```bash
cd /home/liuzeqi/EAI/main/Go2_Codebase
conda activate isaaclab
cd integration
./run_rgbd_validation.sh
```

成功标准：

- 界面顶部明确显示 `DRY-RUN ONLY`；
- 左侧 RGB 有实例轮廓，右侧为对齐深度而不是纯黑；
- 目标标签显示 `DEPTH OK`，距离随尺量位置变化；
- 左右移动目标时 `yaw_rate` 正负号随方向变化；
- 此阶段机器狗完全不动。

按 `Q` 退出。先查看本次输出目录的 `summary.json` 和 `last_visualization.jpg`，无需阅读
全部终端逐帧信息。

## 8. 真机运动前的强制安全检查

1. 机器狗周围至少留出 2 m 空旷区域，地面防滑；
2. 操作者站在机器狗侧后方，手持遥控器并准备急停；
3. 确认 Nav2、frontier exploration 和其他 Sport API 控制程序全部停止；
4. 机械臂保持 STOWED、夹爪为空，确认 `/arm/task_status` 为
   `READY_STOWED + PAYLOAD_EMPTY`；
5. 确认目标是训练类别之一：黄色方块、白碗或西葫芦；
6. 任一异常立即在两个笔记本终端按 `Ctrl-C`，必要时使用遥控急停。

可先做一次 1 秒直接转向诊断：

```bash
cd /home/liuzeqi/EAI/go2
export ROS_DOMAIN_ID=0
source go2_ros2_nav/setup_go2_nav.sh
/usr/bin/python3 /home/liuzeqi/EAI/main/Go2_Codebase/integration/diagnose_unitree_sport_turn.py \
  --execute --yaw-rate -0.20 --duration 1.0
```

已有实测结果为约 `-8.3 deg`，说明 `/api/sport/request` 运动链可用。

## 9. 启动不建图的实机捡垃圾闭环

保持 Orin 发送器运行，再打开两个笔记本终端。

终端 A（不要激活 Conda）：

```bash
cd /home/liuzeqi/EAI/main/Go2_Codebase/integration
./build_gateway_interfaces.sh  # 首次运行一次
cd /home/liuzeqi/EAI/go2
export ROS_DOMAIN_ID=0
source go2_ros2_nav/setup_go2_nav.sh
cd /home/liuzeqi/EAI/main/Go2_Codebase/integration
./run_go2_task_gateway.sh --execute
```

必须看到 `LIVE gateway armed`。终端 B：

```bash
cd /home/liuzeqi/EAI/main/Go2_Codebase
conda activate isaaclab
cd integration
./run_trash_collection_live.sh --execute
```

必须看到 `LIVE FOLLOW - ROBOT COMMAND OUTPUT ENABLED`。正常行为顺序：

1. `search`：原地旋转找目标；
2. `align` / `approach`：转向并以不超过 0.10 m/s 接近；
3. 目标进入近场后，平移速度归零，但仍允许小角度转向居中；
4. 同一目标保持在中心容差内连续 3 秒；
5. 以 `0.08 m/s` 向前移动 `0.20 m`，并监控横向与偏航漂移；
6. 用 360° 雷达点云检查 Go2 携带机械臂时左右旋转会扫过的空间，同时比较相机左右近场
   余量；任一侧不同时满足雷达和相机门槛，就不选择该侧；
7. 从安全候选中选择雷达扫掠余量更大的一侧原地转约 97°，用 yaw 里程计闭环确认；
8. 转身完成后以 `0.05 m/s` 横移 `0.17 m`，确认漂移满足门槛；
9. 沿转身后的机身正前方以 `0.05 m/s` 前进 `0.10 m`，通过里程计和 LiDAR 扫掠检查；
10. STOPMOVE 后卧倒，进入 `waiting_arm_pick`；
11. 网关自动发送一次 `PickObject(stop_after=4)`；它必须先看到 `PICKING`，再同时确认
   Action 成功以及 `READY_CARRY + PAYLOAD_HELD`；失败时锁停且不自动重试；
12. Go2 起身并进入 `payload_transport_ready`，保持停车等待投放导航。

## 10. 关键参数

正式参数集中在两个脚本顶部，修改前先保留本节数值作为回退基线：

- `run_trash_collection_live.sh`：相机地址、模型、感知超时和候选速度；
- `run_go2_task_gateway.sh`：真机限速、看门狗、3 秒确认、97° 转向、避障门槛和机械臂
  状态握手。

不要通过放大速度来掩盖目标抖动或距离误差。后续接入新 policy 时，应保持
`[forward, lateral, yaw_rate] + stop + state + target_id + timestamp` 语义不变，只替换执行端。

## 11. 常见问题

| 现象 | 原因与处理 |
| --- | --- |
| `No device connected` | D435i 接在机器狗 Orin，不在笔记本；应运行网络 RGB-D 入口 |
| OpenCV `cvShowImage` 未实现 | 环境是 headless OpenCV；程序会使用 Tk/Pillow，勿强制调用 HighGUI |
| 右侧深度全黑 | 使用了旧 RGB-only 5600 链路；改用 Orin RGB-D TCP 5601 |
| `rclpy._rclpy_pybind11` 缺失 | 在 Conda Python 3.11 中启动了 ROS 2；网关必须使用 `/usr/bin/python3` |
| 有 yaw 命令但狗不转 | 旧 Twist 桥未正确执行；当前正式网关直接使用 Unitree Sport API |
| `command_packet_timeout` | RGB-D 帧率较低或网络抖动；当前基线看门狗为 1.2 s，不要降回 0.5 s |
| 目标太近后丢失 | D435i 近场盲区；近场状态会停止平移并保留居中，后续交给末端相机 |
| 旧目标消失后不选新目标 | 确认使用连续跟随入口；姿态循环结束后网关会清除旧目标锁存 |
| 进程持续输出但不运动 | 查看网关终端是否锁存 STOP；修复原因并重新启动，禁止绕过锁存 |

## 12. 自动测试

```bash
cd /home/liuzeqi/EAI/main/Go2_Codebase
PYTHONPATH=navigation:. python -m unittest discover -s navigation/tests -v
PYTHONPATH=navigation:. python -m unittest discover -s integration/tests -v
PYTHONPATH=vision:navigation:. python -m unittest discover -s vision/tests -v
python -m compileall -q integration navigation/go2_navigation
bash -n integration/*.sh integration/orin/*.sh
```

软件测试通过只说明逻辑和接口一致，不能替代每次实机前的安全检查。

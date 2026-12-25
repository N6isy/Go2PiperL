# Vision：Go2 RGB-D 感知运行模块

本目录是机器狗自动捡垃圾项目的视觉模块，负责处理主视角 RGB-D 数据，输出垃圾检测、实例分割和三维几何结果，供导航及后续抓取模块使用。

当前版本为 `perception_runtime_v1_20260801`，执行链路如下：

```text
D435i RGB + 对齐深度
  → YOLO11m-seg 实例分割
  → mask 内部深度取样
  → 三维尺寸/工作距离过滤
  → 可视化与结构化 Detection3D 结果
```

模型只使用 RGB 图像推理；深度图用于模型后的几何验证，以过滤白墙、桌腿、线圈等物理尺寸明显不合理的误检。冻结模型权重位于 `weights/best.pt`。

## 环境安装

进入本目录，在负责视觉模块的 Python 环境中安装依赖：

```bash
cd vision
python -m pip install -r requirements.txt
```

代码不绑定特定 Conda 环境或 Python 绝对路径，启动脚本默认使用当前 Shell/终端中的 `python`。

## RealSense 实时运行

运行前将 D435i 连接到 USB 3.x 接口，并关闭 `realsense-viewer`、ROS 或其他占用相机的程序。默认自动选择当前连接的 RealSense；同时连接多台相机时，在 `configs/runtime.yaml` 中填写 `camera.serial`。

Linux：

```bash
chmod +x run_visualization.sh
./run_visualization.sh dog
```

Windows：

```bat
run_visualization.cmd
```

Windows 脚本启动后输入 `1` 选择机器狗模式，输入 `2` 选择机械臂模式。默认界面左侧为 RGB 分割结果，右侧为对齐到 RGB 的深度图。

运行时快捷键：

- `Q` / `Esc`：退出。
- `S`：保存当前 RGB、深度、可视化和 JSON 到 `captures/`。
- `D`：切换左右分屏、RGB 或深度视图。
- `R`：显示或隐藏被过滤的候选。
- `Space`：暂停或继续。

## 离线 RGB-D 数据

已有对齐 RGB-D 数据时，可以直接调用离线入口：

```bash
python -m perception_runtime.offline_demo \
  --dataset /path/to/saved_rgbd_dataset \
  --stem cap_20260801_082106_0001 \
  --config configs/runtime.yaml \
  --profile dog \
  --output offline_example
```

Windows 也可以先编辑 `run_offline_example.cmd` 顶部的 `DATASET` 和 `STEM`，再运行该脚本。`examples/real_rgbd_validation/` 保存了一帧固定的实机输出结果，用于人工核对可视化和结构化字段；它不包含原始 RGB-D 输入数据。

## Pipeline 调用接口

闭环主程序通过 `PerceptionRuntime.process(...)` 调用视觉模块：

```python
from vision.perception_runtime import CameraIntrinsics, PerceptionRuntime

runtime = PerceptionRuntime("vision/configs/runtime.yaml", profile="dog")
objects = runtime.process(color_bgr, aligned_depth_m, intrinsics)

navigation_candidates = [obj for obj in objects if obj.accepted]
for obj in navigation_candidates:
    print(obj.class_name, obj.status, obj.position_camera_m, obj.bearing_deg)
```

如果主程序以 `vision/` 为工作目录，也可以直接使用：

```python
from perception_runtime import CameraIntrinsics, PerceptionRuntime
```

输入要求：

- `color_bgr`：OpenCV BGR 图像，形状为 `H × W × 3`，类型为 `uint8`。
- `aligned_depth_m`：已对齐到 RGB 的二维米制深度，形状为 `H × W`。
- `intrinsics`：对齐后 RGB 图像对应的相机内参。

输出是 `Detection3D` 列表。完整字段与过滤原因见 [`API.md`](API.md)。导航模块通常使用 `accepted`、`status`、`bearing_deg`、`depth_m` 和 `position_camera_m`。

坐标采用 RealSense 光学坐标系：`+X` 向图像右侧、`+Y` 向下、`+Z` 向前，单位为米。`position_camera_m` 尚未应用相机到狗体的外参，集成时需要使用时间同步的 `T_base_camera` 转换到狗体坐标系。

## 结果状态

| 状态 | 含义 | 下游建议 |
| --- | --- | --- |
| `depth_verified` | 类别、距离和物理尺寸均通过 | 可交给导航或抓取候选模块。 |
| `rgb_only_far` | 远处小目标，RGB 已识别但深度不足 | 导航可暂时保留，靠近后复核。 |
| `rgb_only_near` | 近距大目标，可能进入 D435i 近距盲区 | 仅作视觉提示，不直接生成精确抓取位姿。 |
| `rejected` | 距离、尺寸或深度质量不合理 | 不交给动作模块。 |

机器狗 `dog` profile 重视远距离召回，允许保留远处无可靠深度的小目标；机械臂 `arm` profile 更保守，要求近距离的可靠几何信息。两种模式使用同一模型，仅后处理策略不同。

## 当前边界

- 本模块只做感知与可视化，不发送机器狗或机械臂控制指令。
- 不做跨帧跟踪或重复实例合并。
- 不使用固定世界地面高度，相机安装到狗头或机械臂后均可运行。
- D435i 过近时深度可能失效，`rgb_only_near` 不能视为精确抓取位姿。
- 当前物理尺寸先验仅适用于已训练的白碗、5 cm 黄色方块和约 15 cm 西葫芦。

## 目录结构

```text
configs/                 相机、模型、类别尺寸和 dog/arm 配置
perception_runtime/      可复用 Python 感知代码
tests/                   深度过滤回归测试
examples/                实机 RGB-D 验证结果示例
weights/best.pt          冻结发布权重
API.md                   Detection3D 接口说明
run_visualization.sh     Linux 实时可视化入口
run_visualization.cmd    Windows 实时可视化入口
```

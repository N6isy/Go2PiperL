# Simulator

本目录是从 ATEC 2026 Simulation Challenge 的 Task B（Garbage Collection）思路迁移来的导航仿真入口。它保留 ATEC 的“仿真场景与 `solution.py` 控制算法分离”方式，但不复制比赛计分系统，也不注册新的仓库级 Python 包。

闭环数据流为：

```text
Go2 前置 RGB-D → vision/PerceptionRuntime → navigation/GarbageNavigationController
                 → [vx, vy, wz] → locomotion/RSL-RL policy → Go2 关节动作
```

navigation 与 locomotion 的统一仿真验收项目、指标和完成标准见
[`NAVIGATION_LOCOMOTION_BENCHMARK.md`](NAVIGATION_LOCOMOTION_BENCHMARK.md)。核心验收使用
仿真目标真值隔离 vision 误差，现有 RGB-D 全链路作为独立回归项。

一键运行完整核心测评：

```bash
cd simulator
./run_benchmark.sh
```

脚本以 60 个并行环境执行速度跟踪和目标闭环矩阵，默认跑 seeds `42/123/2026`。每次结果写入
`output/nav_locomotion_benchmark/run_<时间>/`：`summary.json` 给出总 PASS/FAIL，
`results.csv/json` 保存逐用例指标，`manifest.json` 固定版本信息；启用 `SAVE_STEP_LOG` 时还会
生成压缩逐步日志 `steps.jsonl.gz`。任一阻塞用例失败时脚本返回非零退出码。

## 与 ATEC Task B 的差异

- 使用 Isaac Lab 原版 Unitree Go2，不加载机械臂、机械爪或其他负载。
- 在 Go2 `base` 前方挂载 640×480 RGB-D 相机；相机输出直接适配现有视觉模块的 BGR、米制对齐深度和针孔内参接口。
- 每次启动按 `SEED` 随机摆放 `TRASH_COUNT` 个垃圾，类别只包含 `bowl`、`yellow_cube` 和 `zucchini`。三类至少各出现一次（数量不少于 3 时）。
- 仿真主程序只加载 `assets/usd/` 中预先生成的 USD，不在启动过程中做模型转换。一次性转换方式见 [`assets/README.md`](assets/README.md)。
- 不包含比赛计分或抓取物理仿真。机器狗到达目标后发出完成事件，runner 会把对应垃圾移到地下，模拟“已经捡走”，然后继续寻找下一件垃圾。
- 支持无桌面服务器的 headless 运行和 MP4 录制。

## 环境准备

使用已经安装 Isaac Sim 5.1、Isaac Lab 2.3.2 和 RSL-RL 3.0.1 的当前 Python 环境：

```bash
cd locomotion
python -m pip install -e source/robot_lab

# 同一个 Python 环境还需要视觉推理依赖；仿真不需要 RealSense 驱动。
python -m pip install ultralytics opencv-python PyYAML
```

需要一个与 `TASK_NAME` 匹配的 RSL-RL 行走 checkpoint（训练输出的 `model_*.pt`）。可在 `run.sh` 顶部填写 `CHECKPOINT_PATH`；留空时会从 `locomotion/logs/rsl_rl/<experiment>/` 自动选择最新 checkpoint。

运行前可以快速检查关键文件和 RSL-RL 版本：

```bash
cd simulator
test -f model_39999.pt
test -f ../vision/weights/best.pt
python -c "import importlib.metadata as m; print(m.version('rsl-rl-lib'))"
```

最后一条应输出 `3.0.1`。本仓库现有 Robot Lab actor 和 checkpoint 使用 v3 API；若装成 v4/v5，通常会出现 `No module named 'rsl_rl.networks'`。

## 一键运行与录制

先编辑 `run.sh` 顶部的配置区，然后执行：

```bash
cd simulator
./run.sh
```

默认参数会同时启用 `--headless`、RGB-D 相机和视频录制。当前 `run.sh` 输出位于 `output/continuous_demo/`：

- `videos/*.mp4`：固定俯视第三人称仿真视频；
- `detections.jsonl`：每次视觉推理的结构化结果、算法状态和速度指令；
- `run_manifest.json`：本次 checkpoint、随机种子和垃圾布局。

`run.sh` 顶部是唯一需要编辑的用户配置区：

| 配置 | 含义 | 当前值 |
| --- | --- | --- |
| `TASK_NAME` | Robot Lab 注册的 Go2 locomotion task | `unitree_go2_random_mlp` |
| `ROBOT_LAB_CONFIG` | locomotion YAML | `../locomotion/run/train_go2_mlp.yaml` |
| `CHECKPOINT_PATH` | 行走模型；相对路径以 `simulator/` 为基准 | `model_39999.pt` |
| `VISION_CONFIG` / `VISION_MODEL` | 视觉运行配置与权重 | `../vision/...` |
| `TRASH_COUNT` / `SEED` | 垃圾数量和可复现布局 | `9` / `42` |
| `MAX_STEPS` | 仿真总步数 | `1200` |
| `PERCEPTION_EVERY` | 每隔多少仿真步执行一次视觉推理 | `5` |
| `VIDEO_LENGTH` | 最多录制多少步 | `1200` |
| `HEADLESS` / `RECORD_VIDEO` | 无窗口运行与录像开关 | `true` / `true` |

脚本始终使用当前 Shell 环境中的 `python`，不会自动切换 Conda 环境。

## 短测试与持续演示

首次改动后建议先把 `run.sh` 顶部改成：

```bash
MAX_STEPS="300"
VIDEO_LENGTH="300"
OUTPUT_DIR="output/smoke_test"
```

这会生成约 6 秒的短视频，适合验证场景加载、视觉、导航、policy 和录像是否都能启动。确认无误后再恢复：

```bash
MAX_STEPS="1200"
VIDEO_LENGTH="1200"
OUTPUT_DIR="output/continuous_demo"
```

在当前仿真步长下约录制 24 秒，可以观察多个目标连续完成。已有一次基准运行在 1200 步内连续完成了 6 件垃圾；具体数量会随布局、检测和运动轨迹变化。

如果 OBJ 或纹理更新，在 Isaac Lab 环境中单独运行 `python assets/convert_to_usd.py --headless --force`，然后提交新的 `assets/usd/`。转换逻辑与主仿真入口完全分离。

## 修改导航算法

导航实现位于 `navigation/go2_navigation/`。`solution.py` 只负责把 `vision.PerceptionRuntime` 的 `Detection3D` 显式转换为导航 DTO，保持仿真、视觉和导航模块边界清晰。

当前状态机会旋转搜索、锁定一个目标、对准并接近，在约 0.42–0.46 m 或目标即将离开 RGB-D 下边缘时标记完成。仿真收到完成事件后会把对应垃圾移出场景，再跟踪视野内的下一个目标或恢复旋转搜索。避障可通过 `NavigationPlanner` 接口注入，无需修改仿真循环。

模块职责如下：

- `solution.py`：把视觉 `Detection3D` 转换为 `TargetObservation`，再把 `NavigationDecision` 转换为 runner 字典；
- `run_simulator.py`：启动 Isaac Lab、读取 RGB-D、运行 perception/controller/policy、消费完成事件和写日志；
- `scenario.py`：配置平地、前置相机、垃圾布局和演示期事件；
- `navigation/go2_navigation/`：所有可复用导航算法。

不要把避障、目标选择或搜索策略直接写入 `solution.py` 或 `run_simulator.py`。导航接口和扩展方式见 [`../navigation/API.md`](../navigation/API.md) 与 [`../navigation/README.md`](../navigation/README.md)。

## 输出日志说明

`detections.jsonl` 每一行对应一次感知更新，主要字段包括：

- `step`、`state`、`command`：仿真步、导航状态和 `[vx, vy, wz]`；
- `target`、`target_id`：当前锁定目标；
- `completion`：一次性完成事件及触发原因；
- `retired_trash`：仿真实际移除的场景物体和剩余数量；
- `completed_count`：本次运行累计完成目标数；
- `detections`：该帧完整视觉结果。

快速查找所有完成事件：

```bash
rg '"completion": \{' output/continuous_demo/detections.jsonl
```

## 常见问题

### `No module named 'rsl_rl.networks'`

当前环境装了不兼容的新版 RSL-RL。进入 `locomotion/` 重新安装本地 Robot Lab 会按模块依赖安装 `rsl-rl-lib==3.0.1`：

```bash
cd locomotion
python -m pip install -e source/robot_lab
```

### 找不到 checkpoint 或视觉模型

所有相对路径都以 `simulator/` 为基准。检查 `run.sh` 顶部的 `CHECKPOINT_PATH`、`VISION_CONFIG` 和 `VISION_MODEL`，不要把个人用户名或 Conda 绝对路径写入脚本。

### 找不到垃圾 USD

先确认 `assets/usd/` 已存在。如果只拿到了 OBJ 源文件，在同一个 Isaac Lab 环境运行：

```bash
cd simulator
python assets/convert_to_usd.py --headless --force
```

### 视频未生成

确认 `RECORD_VIDEO="true"`，并检查 `output/<本次目录>/videos/`。视频只记录第三人称 overview；前置 RGB-D 的结构化推理结果写在 `detections.jsonl`。

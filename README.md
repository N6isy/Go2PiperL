# Go2 自动捡垃圾

## 当前真机项目学习入口

面向初学者的完整 Markdown 教程见：[Go2 × D1 从零读懂真机系统](integration/docs/learning/README.md)。包含架构、三轮状态机、视觉、ROS与坐标、地图导航、运动控制、机械臂、部署、问题案例及离线练习。当前演示模式与验证边界以教程及[最新操作手册](integration/docs/CURRENT_THREE_CYCLE_START_CN.md)为准；下文同时保留仿真和早期模块协作说明，不应把仿真RL执行链直接当作当前Sport真机执行链。

本仓库用于协作开发机器狗自动捡垃圾项目。各模块按子目录独立维护，开发和运行时进入对应目录即可；仓库本身不提供统一的包注册或启动框架。

当前已经可以在 Isaac Lab 中持续运行以下闭环：旋转搜索垃圾、锁定并走到目标前、将其标记为已完成，然后继续处理视野内的下一个目标。没有可见目标时，机器狗会恢复旋转搜索。

## 目录结构

| 目录 | 模块 | 职责 |
| --- | --- | --- |
| [`vision/`](vision/) | 视觉感知 | 处理机器狗主视角图像，完成垃圾检测与分割，并向导航模块提供感知结果。 |
| [`navigation/`](navigation/) | 导航 | 接收主视角垃圾感知结果，生成让机器狗移动到目标垃圾面前的导航指令。 |
| [`locomotion/`](locomotion/) | 机器狗行走 | 基于 Robot Lab / Isaac Lab 的强化学习训练与推理代码，负责机器狗底层行走控制。 |
| [`simulator/`](simulator/) | 闭环仿真 | 基于 ATEC Task B 思路，在 Go2 RGB-D 场景中串联视觉、导航算法与行走网络，并支持 headless 录像。 |
| [`integration/`](integration/) | 实机集成 | 串联机载 D435i、视觉决策、安全网关和 Go2 动作流程。 |
| [`docs/`](docs/) | 项目文档 | 保存完整复现手册与阶段周报。 |

每个模块的环境、依赖和使用方法由其子目录内的 README 说明。

## 闭环数据流

```text
Go2 前置 RGB-D
  → vision：检测、实例分割、深度验证
  → navigation：目标生命周期与高层速度命令 [vx, vy, wz]
  → locomotion：RSL-RL policy 输出关节动作
  → simulator / 实机：执行动作并提供下一帧观测
```

模块间通过显式接口协作：视觉模块输出 `Detection3D`，集成层将其转换为导航模块的 `NavigationFrame`，导航模块返回 `NavigationDecision`。Isaac Lab 类型、YOLO 类型和 RSL-RL 类型都不应进入 `navigation/`。

## 项目任务状态机

根目录的 [`state_machine.py`](state_machine.py) 是各模块协作的最小状态契约。`GO2` 定义整体状态，`MODULE` 分别定义视觉、导航、运控、机械臂和外部控制状态。各模块维护自己的当前状态，并把确认后的模块状态交给 `State.transit()`；合法则转移，非法则返回 `False` 且整体状态不变。当前实机三轮监督器与Sport网关使用更细的状态实现，见教学文档。

整体状态分为两层：`WAITING`、`DONE` 属于 `IDLE`，其余工作状态属于 `BUSY`。

```mermaid
stateDiagram-v2
    direction LR

    state IDLE {
        [*] --> WAITING
        DONE --> WAITING: tick / 5 s
    }

    state BUSY {
        SEARCHING --> NAVIGATING_TARGET: VISION.FOUND
        NAVIGATING_TARGET --> GRASPING: NAV.IN_POSITION_TRASH
        GRASPING --> NAVIGATING_BIN: ARM.HOLD
        NAVIGATING_BIN --> PLACING: NAV.IN_POSITION_BIN
        PLACING --> SEARCHING: ARM.RELEASED
    }

    WAITING --> SEARCHING: CONTROL.START
    SEARCHING --> DONE: VISION.CLEAR / search timeout
    BUSY --> DONE: CONTROL.STOP
```

[GitHub 官方文档](https://docs.github.com/zh/get-started/writing-on-github/working-with-advanced-formatting/creating-diagrams)确认 Markdown 文件中的 `mermaid` fenced code block 可以直接渲染。若使用的本地 Markdown 预览器不支持 Mermaid，仍可参考下面的转移表。

| 当前整体状态 | 触发模块状态 | 下一整体状态 |
| --- | --- | --- |
| `GO2.IDLE.WAITING` | `MODULE.CONTROL.START` | `GO2.BUSY.SEARCHING` |
| `GO2.BUSY.SEARCHING` | `MODULE.VISION.FOUND` | `GO2.BUSY.NAVIGATING_TARGET` |
| `GO2.BUSY.NAVIGATING_TARGET` | `MODULE.NAV.IN_POSITION_TRASH` | `GO2.BUSY.GRASPING` |
| `GO2.BUSY.GRASPING` | `MODULE.ARM.HOLD` | `GO2.BUSY.NAVIGATING_BIN` |
| `GO2.BUSY.NAVIGATING_BIN` | `MODULE.NAV.IN_POSITION_BIN` | `GO2.BUSY.PLACING` |
| `GO2.BUSY.PLACING` | `MODULE.ARM.RELEASED` | `GO2.BUSY.SEARCHING` |
| `GO2.BUSY.SEARCHING` | `MODULE.VISION.CLEAR` 或搜索超时 | `GO2.IDLE.DONE` |
| 任意非 `DONE` 状态 | `MODULE.CONTROL.STOP` | `GO2.IDLE.DONE` |
| `GO2.IDLE.DONE` | 进入后满 5 秒并调用 `tick()` | `GO2.IDLE.WAITING` |

模块接入的最小模式如下：

```python
from state_machine import GO2, MODULE, State

state = State(GO2.BUSY.NAVIGATING_TARGET)
nav_state = MODULE.NAV.IN_POSITION_TRASH

assert state.transit(nav_state)
assert state.value is GO2.BUSY.GRASPING

# 非法触发条件返回 False，state.value 不发生变化。
assert not state.transit(MODULE.VISION.FOUND)

# 实际集成主循环每轮调用，处理搜索超时和 DONE 的 5 秒计时。
state.tick()
```

搜索时限和 `DONE` 保持时间集中在文件顶部。搜索模块在覆盖率条件满足时，将自己的状态设为 `MODULE.VISION.CLEAR` 并触发转移。模块应只上报已确认的状态：例如单帧检测不直接等于 `FOUND`，导航也只有在姿态和距离都进入抓取甜区后才设为 `IN_POSITION_TRASH`。

## 最快运行闭环演示

准备一个已经安装 Isaac Sim 5.1、Isaac Lab 2.3.2、RSL-RL 3.0.1 和视觉依赖的 Python 环境，然后：

```bash
cd locomotion
python -m pip install -e source/robot_lab

cd ../simulator
# 先检查 run.sh 顶部的模型、任务和输出目录配置
./run.sh
```

默认脚本以 headless 模式运行 1200 步并录制视频，输出到 `simulator/output/continuous_demo/`。详细环境检查、短测试配置及常见错误见 [`simulator/README.md`](simulator/README.md)。

## D435i 真机视觉捡垃圾流程

当前实机集成支持 Orin 采集 D435i 对齐 RGB-D、笔记本目标识别与决策、受监督的
Unitree Sport 控制，以及“接近—居中确认—前进交接—卧倒—起身—继续搜索”的任务循环。
完整复现步骤见 [`docs/REPRODUCTION_GUIDE.md`](docs/REPRODUCTION_GUIDE.md)。

只验证感知与决策、完全不向机器狗发送任何命令时：

```bash
cd integration
./run_rgbd_validation.sh
```

该入口不导入 ROS 2、Unitree SDK 或 locomotion policy，只在终端显示并保存完整
`[vx, vy, wz]` 决策、安全状态和停止原因。运行方式、日志和验证顺序见
[`integration/README.md`](integration/README.md)。本周完成内容见
[`docs/WEEKLY_REPORT_2026_W33.md`](docs/WEEKLY_REPORT_2026_W33.md)。

视觉导航与真机 policy 控制脚本的候选接口、安全优先级和待确认项见
[`integration/docs/LOCOMOTION_INTERFACE.md`](integration/docs/LOCOMOTION_INTERFACE.md)。

## 协作约定

- 视觉算法、配置和权重只放在 `vision/`；不要在导航或仿真中复制检测逻辑。
- 高层目标选择、跟踪、搜索和避障只放在 `navigation/`；`simulator/solution.py` 仅作为类型适配层。
- 低层步态、训练配置和 checkpoint 兼容逻辑放在 `locomotion/`。
- 场景、相机、垃圾生成、录像及各模块串联放在 `simulator/`。
- 各模块保持独立，不要在仓库根目录增加统一的 Python 安装包。
- 修改公共数据结构前，先检查相邻模块调用方，并同步更新对应模块的 `API.md` 和测试。

建议提交前至少运行自己模块的测试；涉及闭环接口时，再执行一次 simulator 短测试。

## Locomotion 快速开始

Locomotion 不绑定特定 Conda 环境。请先进入任意已经安装 Isaac Sim、Isaac Lab 及相关依赖的 Python 环境，然后运行：

```bash
cd locomotion
python -m pip install -e source/robot_lab

# 编辑脚本顶部配置后，选择一个入口启动
./run/train_go2_mlp.sh
./run/train_go2_act.sh
```

启动脚本直接使用当前 Shell 环境中的 `python`。完整训练配置和其他用法见 [`locomotion/README.md`](locomotion/README.md)。

导航闭环的仿真与录像入口见 [`simulator/README.md`](simulator/README.md)。

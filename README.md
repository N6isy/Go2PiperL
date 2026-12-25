# Go2PiperL — Unitree Go2 (v19 RL Locomotion) + PiPER-L Open-Vocabulary Mobile Manipulation

面向真机工程落地的 **Unitree Go2 EDU（v19 RL 运控）+ AgileX PiPER-L 6-DoF 机械臂** 开放世界多目标移动抓取与自动返篮投放系统。

## 系统架构与核心特性（M0–M4 工程落地板）

| 模块 | 目录 / 文件 | 核心职责 |
| :--- | :--- | :--- |
| **单终端统一总控 CLI** | `go2piper.sh` | 单终端集成 `prepare / recover / up / stand / run / grasp / status / logs / park / down / stock`，4 窗格 `tmux` 按序托管 T1–T4 并带健康探针 |
| **开放世界总编排** | `integration/open_trash/` | 定额/清场双模式状态机（`open_trash_mission.py`）、前视开放词汇检测流（`front_yoloe_detector.py`）、3D 实例锁、2 帧快锁与双通道急停 |
| **RL 运控与底盘执行** | `integration/rl_*.py`、`go2_rl_locomotion/` | 50Hz UDP RL 桥接（`Domain 10 / lo` 双域物理隔离）、短距视觉靠近、直线返篮快车道（遇障无缝回退 Nav2）与黄篮分级防撞精停 |
| **PiPER-L 6-DoF 抓取** | `manipulation/piper_l/` | 板端本地 CAN 控制、单帧点云 6-DoF 抓取（`auto_geometry`: `solid_antipodal` / `rim_wall`）、MoveIt 28 部件防撞终审与全阶段异常原子收臂 |
| **开放词汇视觉服务** | `vision/` | 常驻单份显存 YOLOE-11m-seg 统一推理服务（`:18875`），支持前视与腕视语义锚定 |
| **实时监看工作台** | `integration/task_dashboard.py`、`integration/dashboard/` | 纯只读任务监看台（`:8765`，支持 `--rl` 隔离域）：12 路电机温度/力矩/电量、RL FSM 与 PiPER 贴背联锁徽章、双路视觉流与 2D 游戏风战术地图 |

## 硬安全红线（真机强制联锁）

1. **贴背低惯量平衡位**：PiPER-L 在行走、起立与携物期间固定保持 `[0.0°, 61.0°, -6.0°, 0.0°, -50.0°, 0.0°]`；关机防砸靠稳位为 `[0.0°, 1.0°, -1.0°, 0.0°, 27.0°, 0.0°]`。
2. **双重起立机械臂硬联锁**：`rl_locomotion_bridge.py` (`/go2_rl/stand_up`) 与 `open_trash_mission.py` (`stand_up()`) 均默认强核验 `piper_return_guard.py --check-piper-carry`，未贴背严禁 Go2 起立。
3. **板端全阶段原子收臂**：`run_grasp6dof_cycle.py` 与 `piper_basket_drop.py` 离开贴背位后任意阶段异常均自动原路收回贴背位；开发机侧保留 `run_go2.sh recover` 第二道兜底与 `ARM_NOT_STOWED_SAFE_STOP` 趴卧停机机制。
4. **标定哈希锁保护**：`manipulation/piper_l/config/go2_stationary_scene.json` 中 7 个 `preserved_sha256` 与 11 个 `source_sha256` 文件受严格只读校验保护，禁止随意修改。

## 单终端极简运行（真机无线 RL 模式）

完整上电、安全规范与故障速查见唯一权威手册：[docs/GO2_PIPER_FULL_PATROL_OPERATOR_MANUAL_CN.md](docs/GO2_PIPER_FULL_PATROL_OPERATOR_MANUAL_CN.md)。

```bash
./go2piper.sh prepare        # 1. 时钟/无线/can0 + 板端双相机 + M4 监看台 (http://127.0.0.1:8765)
./go2piper.sh recover        # 2. 确认卧倒空载后：机械臂回贴背平衡位
./go2piper.sh up             # 3. 4 窗格 tmux 按序拉起 T1板端RL -> T2雷达中继 -> T3桥接 -> T4定位 + 监看台切 --rl
./go2piper.sh stand          # 4. 过 M0 贴背硬联锁 -> RL 缓起（待 RViz 激光对齐）
./go2piper.sh run 1          # 5. 单件定额彩排（稳通后改 run 3 定额3件 / run sweep 全场清场）
./go2piper.sh park           # 6. 趴稳空载后：8% 柔速防砸收纳 + 停板端相机
./go2piper.sh down           # 7. 逆序安全停 T4/T3/T2/T1 + 停监看台 -> 按序断电
```

随时查看健康体检或 4 路同屏日志：
```bash
./go2piper.sh status         # 纯只读体检（tmux / RL 倾角电量温度 / PiPER 贴背联锁 / 相机 / YOLOE）
./go2piper.sh logs           # 进入 4 分屏实时日志（Ctrl+B 后按 D 脱离不影响后台）
```

## 离线单元测试回归

```bash
# 1. 核心编排 / RL 底盘动作 / 监看台 / 单终端 CLI / PiPER 运行时与 6-DoF 抓取单测
PYTHONPATH=integration:manipulation/piper_l:. /usr/bin/python3 -m pytest \
  integration/open_trash/tests/test_open_trash_mission.py \
  integration/open_trash/tests/test_spatial_trash_memory.py \
  integration/tests/test_rl_gate3_actions_and_mission.py \
  integration/tests/test_task_dashboard.py \
  integration/tests/test_patrol_waypoint_and_basket_filter.py \
  integration/tests/test_go2piper_cli.py \
  manipulation/piper_l/tests/test_go2_runtime.py \
  manipulation/piper_l/grasp_6dof/test_grasp_6dof.py -q

# 2. ROS 2 RL 桥接与起立联锁单测（需 source setup_go2_nav.sh）
source /home/liuzeqi/EAI/go2/go2_ros2_nav/setup_go2_nav.sh
PYTHONPATH="integration:manipulation/piper_l:.:${PYTHONPATH:-}" /usr/bin/python3 -m pytest \
  integration/tests/test_rl_gate1_bridge_and_localization.py -q

# 3. 开放词汇视觉锁单测（conda isaaclab 环境）
PYTHONPATH=integration:manipulation/piper_l:. /home/liuzeqi/miniconda3/envs/isaaclab/bin/python -m pytest \
  -p no:launch_testing -p no:launch_testing_ros -q integration/open_trash/tests/test_open_vocab_and_lock.py
```

# Go2PiperL — Unitree Go2 (RL Locomotion) + PiPER-L Open-Vocabulary Mobile Manipulation

基于 **Unitree Go2 EDU（v19 RL 运控）+ AgileX PiPER-L 6-DoF 机械臂** 的开放世界多目标移动抓取与自动返篮投放系统。

## 模块说明

| 模块 | 路径 | 职责 |
| :--- | :--- | :--- |
| **系统控制入口** | `go2piper.sh` | 统一命令行入口，托管 `prepare / recover / up / stand / run / grasp / status / logs / park / down / stock` |
| **开放世界编排** | `integration/open_trash/` | 定额/清场任务状态机（`open_trash_mission.py`）、前视检测流（`front_yoloe_detector.py`）与 3D 目标锁 |
| **RL 运控与底盘执行** | `integration/rl_*.py`、`go2_rl_locomotion/` | 50Hz UDP RL 桥接（`Domain 10 / lo` 隔离域）、视觉靠近、直线返篮（`direct-return-basket`）与黄篮防撞精停 |
| **PiPER-L 6-DoF 抓取** | `manipulation/piper_l/` | 板端 CAN 控制、点云 6-DoF 抓取（`auto_geometry`）、MoveIt 防撞校验与异常自动收臂 |
| **开放词汇视觉服务** | `vision/` | 常驻单份显存 YOLOE-11m-seg 推理服务（`:18875`），提供前视与腕视接口 |
| **实时任务监看台** | `integration/task_dashboard.py`、`integration/dashboard/` | 纯只读监控页面（`:8765`）：12 路电机温度/力矩/电量、RL 与 PiPER 联锁状态、双路相机与 2D 战术地图 |

## 安全约束

1. **机械臂贴背平衡位**：行走、起立与携物期间固定保持 `[0.0°, 61.0°, -6.0°, 0.0°, -50.0°, 0.0°]`；关机收纳位为 `[0.0°, 1.0°, -1.0°, 0.0°, 27.0°, 0.0°]`。
2. **起立机械臂联锁**：`rl_locomotion_bridge.py` (`/go2_rl/stand_up`) 与 `open_trash_mission.py` 均强制核验机械臂贴背状态，未贴背禁止 Go2 起立。
3. **异常自动收臂**：`run_grasp6dof_cycle.py` 与 `piper_basket_drop.py` 任意阶段异常自动收回贴背位；回收失败时触发 `ARM_NOT_STOWED_SAFE_STOP` 拒绝起立。
4. **标定哈希锁**：`manipulation/piper_l/config/go2_stationary_scene.json` 中 7 个 `preserved_sha256` 与 11 个 `source_sha256` 文件受只读校验保护。

## 运行步骤

详细上电规范、参数说明与故障排查请见：[docs/GO2_PIPER_FULL_PATROL_OPERATOR_MANUAL_CN.md](docs/GO2_PIPER_FULL_PATROL_OPERATOR_MANUAL_CN.md)。

```bash
./go2piper.sh prepare        # 系统与通信准备 + 板端双相机 + 监看台 (http://127.0.0.1:8765)
./go2piper.sh recover        # 确认卧倒空载后：机械臂回贴背平衡位
./go2piper.sh up             # 启动 RL 控制器、雷达中继、UDP 桥接、纯定位与监看台隔离域
./go2piper.sh stand          # 校验贴背后缓起进入 RL_ACTIVE，确认定位对齐
./go2piper.sh run 1          # 定额抓取 1 件（多件可用 run 3，清场可用 run sweep）
./go2piper.sh park           # 确认趴稳空载后：柔速收纳机械臂 + 停止板端相机
./go2piper.sh down           # 按序停止后台服务与监看台，随后关闭电源与空开
```

查看状态与日志：
```bash
./go2piper.sh status         # 只读体检
./go2piper.sh logs           # 查看四路实时日志（Ctrl+B 后按 D 脱离）
./go2piper.sh rviz           # 单独重开 Domain 10 RViz 窗口
```

## 真机实测验证记录

- **无线 RL 开放世界三物全自动闭环验证（2026-12-26，`open_trash_20261226_223541`）**
  - 命令：`./go2piper.sh run 3`（无线 `v19 RL` 运控 + `Domain 10 / lo` 双域隔离 + `YOLOE-11m-seg` 5 类动态词表 + 板端 `grasp6dof`）
  - 结果：**3/3 全部抓取并精准投入黄篮，0 次失败重试**，总耗时 **7 分 24 秒**（`22:36:04` → `22:43:28`），全程最高电机温度 `35°C`，机械臂全程严格保持贴背平衡位：
    1. `T01` 废纸团（`crumpled paper ball`）：抓取耗时 `41.34s`，单轮总耗时 `99.63s`
    2. `T02` 碗（`bowl`）：抓取耗时 `35.45s`，单轮总耗时 `113.90s`
    3. `T03` 黄色立方体（`yellow cube`）：抓取耗时 `31.90s`，单轮总耗时 `111.59s`

## 离线单元测试

```bash
# 1. 核心编排 / 底盘动作 / 监看台 / CLI / PiPER 运行时与 6-DoF 抓取
PYTHONPATH=integration:manipulation/piper_l:. /usr/bin/python3 -m pytest \
  integration/open_trash/tests/test_open_trash_mission.py \
  integration/open_trash/tests/test_spatial_trash_memory.py \
  integration/tests/test_rl_gate3_actions_and_mission.py \
  integration/tests/test_task_dashboard.py \
  integration/tests/test_patrol_waypoint_and_basket_filter.py \
  integration/tests/test_go2piper_cli.py \
  manipulation/piper_l/tests/test_go2_runtime.py \
  manipulation/piper_l/grasp_6dof/test_grasp_6dof.py -q

# 2. ROS 2 RL 桥接与起立联锁（需 source setup_go2_nav.sh）
source /home/liuzeqi/EAI/go2/go2_ros2_nav/setup_go2_nav.sh
PYTHONPATH="integration:manipulation/piper_l:.:${PYTHONPATH:-}" /usr/bin/python3 -m pytest \
  integration/tests/test_rl_gate1_bridge_and_localization.py -q

# 3. 开放词汇视觉锁（conda isaaclab 环境）
PYTHONPATH=integration:manipulation/piper_l:. /home/liuzeqi/miniconda3/envs/isaaclab/bin/python -m pytest \
  -p no:launch_testing -p no:launch_testing_ros -q integration/open_trash/tests/test_open_vocab_and_lock.py
```

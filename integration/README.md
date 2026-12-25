# Go2 视觉捡垃圾实机集成

> **新读者请先看：[完整项目教学文档](docs/learning/README.md)。** 当前上机步骤见[三轮操作手册](docs/CURRENT_THREE_CYCLE_START_CN.md)。本页下方保留了早期无地图视觉与真实抓取联调说明，其中日期、状态、参数和旧归位命令不全部适用于当前固定腕空载演示；不要直接据旧示例启动。教学文档已区分当前实现、历史验收及未解决问题。

本目录把团队已有的垃圾识别、导航决策和 Go2 真机运动串成一个不依赖地图的闭环：

```text
D435i（机器狗上）
  -> Orin 对齐 RGB-D 并经 TCP 发送
  -> 笔记本识别垃圾、估计距离、选择目标
  -> 高层指令 [forward, lateral, yaw_rate]
  -> 带看门狗的 Unitree Sport 控制网关
  -> 接近、居中确认、交接动作、继续搜索
```

完整的从零复现步骤见 [`../docs/REPRODUCTION_GUIDE.md`](../docs/REPRODUCTION_GUIDE.md)。
当前设备已经部署完、由操作员亲自进行联合真机实验时，使用
[`../docs/INTEGRATED_REAL_ROBOT_OPERATOR_GUIDE_CN.md`](../docs/INTEGRATED_REAL_ROBOT_OPERATOR_GUIDE_CN.md)。

## 正式文件

| 文件 | 作用 | 运行位置 |
| --- | --- | --- |
| `trash_collection_pipeline.py` | 感知、目标跟踪、决策、日志与图形界面主程序 | 笔记本 `isaaclab` 环境 |
| `go2_sport_task_gateway.py` | 校验命令、限速、超时、里程计确认及姿态动作 | 笔记本 ROS 2 系统 Python |
| `run_rgbd_validation.sh` | 对齐 RGB-D 纯观察验证，不发机器人命令 | 笔记本 |
| `run_go2_task_gateway.sh` | 启动受监督的真机控制网关 | 笔记本 ROS 2 终端 |
| `run_trash_collection_live.sh` | 启动视觉捡垃圾实机流程 | 笔记本 `isaaclab` 终端 |
| `run_integrated_real_task.sh` | 单终端监督器：依序启动板端、网关和视觉流程 | 笔记本宿主机 |
| `manage_go2_board_services.sh` | 后台管理 D1 与狗头 RGB-D，并提供状态/恢复/日志入口 | Go2 Orin |
| `front_camera_to_arm_base.py` | 把 Go2 前相机三维点转换到 D1 `base_link`（不发运动命令） | 笔记本或 Go2 |
| `calibration/` | 双相机联合标定结果、坐标约定和上机验证门槛 | 配置/文档 |
| `orin/` | D435i 对齐 RGB-D 采集、编译及发送程序 | Go2 Orin |
| `docs/LOCOMOTION_INTERFACE.md` | 与后续 policy 运控脚本对接的接口约定 | 文档 |
| `output/` | 每次运行自动生成的本地记录 | 自动生成，不入库 |

旧的 `real_robot_dry_run.py`、`ros2_visual_follow_gateway.py` 及旧名称 shell
脚本仅为兼容已有实验记录，新开发请使用上表中的名称。

## 当前任务状态机

```text
search -> align/approach -> near hold -> centered_confirming (连续 3 s)
  -> 向前移动 0.20 m
  -> 比较 360° 雷达转身扫掠余量 + 前相机左右近场余量
  -> 原地左转或右转约 97°
  -> 里程计确认 -> 朝目标所在侧横移 0.18 m
  -> 沿新机身正前方移动 0.10 m -> STOPMOVE -> 卧倒
  -> 自动发送一次 PickObject(stop_after=4)
  -> Action 成功且 /arm/task_status 确认 READY_CARRY + PAYLOAD_HELD
  -> 起身 -> payload_transport_ready
  -> 视觉网关退出并把唯一运动控制权交给 bounded Nav2
  -> 返回 trash_room_v1 黄色篮子固定停靠位（保持夹持）
```

- 相机安装参数：前向 `0.179 m`、左向 `-0.009 m`、高度 `0.420 m`、下俯 `25°`；
- 常规速度上限：前进 `0.10 m/s`、横移 `0`、转向 `0.35 rad/s`；
- 目标必须连续居中 3 秒才进入后续动作，短暂居中不会触发；
- 居中后以 `0.08 m/s` 前进 `0.20 m`；雷达按 Go2 矩形 footprint 检查左右 97° 转身扫掠
  空间，并以相机近场深度作为第二道门槛；任一方向不满足即不选该方向；
- 转角由机身 yaw 闭环确认，目标 `97°`、容差 `1°`，平移漂移超过 `0.10 m` 即停止；
- 转身后以 `0.05 m/s` 朝目标所在侧横移 `0.18 m`，稍微靠近目标；
- 横移后以 `0.05 m/s` 沿新机身正前方移动 `0.10 m`；里程计、漂移和 LiDAR 平移扫掠通过
  后才 STOPMOVE 并卧倒；
- 狗头 RGB-D 的当前目标点会冻结到 `odom`，趴下后换算成带安全门限的 D1 动态侧向观察
  提示；不可用时才回退到固定 `±0.35 m`；
- 转完、横移并完成最后前进后才卧倒；网关自动发送一次完整抓取，机械臂必须实际经历 `PICKING`，Action
  Result 成功并进入 `READY_CARRY/PAYLOAD_HELD` 后，机器狗才会起身；失败不自动重试；
- 感知、网络、命令包或运动确认异常时发送停止命令并锁存，不会盲走。

当前已使用 Go2 `/utlidar/cloud_deskewed` 360° 点云检查转身扫掠区域，但 footprint 尺寸与
安全余量仍是保守候选值，尚未经过安装 D1 后的障碍物真机标定。第一轮仍必须清空机身
四周，不能在人或易碎物附近测试。

## 推荐：一个终端启动完整流程

完成运动前安全检查后，在笔记本宿主机运行：

**2026-09-23 暂停返篮运动：**篮子已改为正面预停靠，新地图位姿仅为候选，返篮执行在验证标记通过前会拒绝。见 `docs/front_basket_staging_20260923.md`。

```bash
cd /home/liuzeqi/EAI/main/Go2_Codebase/integration
./run_integrated_real_task.sh --execute-return-to-drop
```

若只联调 Go2 全链路并暂时跳过不稳定的 D1 抓取：

```bash
./run_integrated_real_task.sh --commissioning-return-no-payload
```

该模式真实运行 Go2，但不发 D1 PickObject、不伪造机械臂状态、不执行松爪；日志始终带
`COMMISSIONING NO-PAYLOAD`。旧的 `--execute` 只运行到抓取并站起，不自动返篮。

只验证“已站立、无负载”的地图返篮：

```bash
./run_integrated_real_task.sh \
  --commissioning-return-only \
  --confirm GO2_STANDING_NO_PAYLOAD
```

此入口不会把趴下的 Go2 自动站起。返篮专用上限为 `0.08 m/s` 和 `0.20 rad/s`。返篮
全局规划使用 Nav2 `SmacPlannerHybrid` 的 `REEDS_SHEPP` 模型，最小转弯半径为
`0.45 m`；RPP 的 `rotate_to_heading` 已关闭，因此目标位于后方时由规划器选择连续
前进/倒车曲线，不能先原地转。返篮客户端用 `ComputePathToPose` 只规划一次，验证路径
全在运输边界内，再把同一条路径交给 `FollowPath`；不会每秒左右重规划而让转向符号
来回切换。规划路径仍要通过完整 footprint 代价地图和运输边界检查。
若正前方已被挡，只允许后方净空足够时碰撞检查后短退 `0.20 m`，否则不动。
`RETURN_DIAG` 是只读命令/里程计对照；踏步打滑时 odom 偏航可能是假进展，现场实际
运动优先。这套官方 Nav2 组件组合已通过离线测试，尚未完成真机验收。

脚本自动按 `D1 -> 狗头 RGB-D -> Go2 网关 -> 视觉闭环` 启动。按 `Ctrl+C` 会停止视觉、网关
和狗头 RGB-D，但保留 D1 供状态检查和安全恢复。辅助命令：

```bash
./run_integrated_real_task.sh --status
./run_integrated_real_task.sh --arm-status
./run_integrated_real_task.sh --board-logs
./run_integrated_real_task.sh --recover-stowed --confirm STOWED_MOVE
./run_integrated_real_task.sh --stop-board --confirm SAFE_TO_STOP_D1
```

最后两个命令会引起机械臂运动或停止控制，必须严格满足完整操作手册中的安全条件。

## 手动备用：三个启动入口

只有需要逐组件排障或 RViz 时才使用下面的手动方式，不得与单终端监督器同时运行。

Orin：

```bash
cd ~/go2_rgbd_bridge
./run_rgbd_streamer.sh
```

笔记本终端 A（ROS 2 控制）：

```bash
cd /home/liuzeqi/EAI/main/Go2_Codebase/integration
./build_gateway_interfaces.sh  # 仅首次或 d1_interfaces 改动后执行
conda deactivate 2>/dev/null || true
export UNITREE_NET_IFACE=wlp4s0
export ROS_DOMAIN_ID=0
set +u
source /home/liuzeqi/EAI/go2/go2_ros2_nav/setup_go2_nav.sh
set -u
cd /home/liuzeqi/EAI/main/Go2_Codebase/integration
./run_go2_task_gateway.sh --execute
```

`build_gateway_interfaces.sh` 已在内部处理 ROS setup 与 `set -u` 的兼容问题。构建完成后
不需要手工 source `install/d1_gateway_interfaces/setup.bash`，网关启动脚本会自动加载。

网关脚本固定使用 Go2 原生 DDS 所在的 `ROS_DOMAIN_ID=0`，因此机械臂控制栈和网关也
必须在 Domain 0 启动；否则网关会因看不到 `/lf/sportmodestate`、`/api/sport/request` 或
`/arm/task_status` 而拒绝交接。

笔记本终端 B（视觉决策）：

```bash
cd /home/liuzeqi/EAI/main/Go2_Codebase
conda activate isaaclab
cd integration
./run_trash_collection_live.sh --execute
```

`--execute` 是双端独立的显式使能，缺少任意一个都不会驱动机器狗。运行前必须确认没有
Nav2、探索节点或其他程序同时发布 Unitree Sport 指令。

## 纯观察验证

Orin RGB-D 发送器启动后，在笔记本运行：

```bash
cd /home/liuzeqi/EAI/main/Go2_Codebase
conda activate isaaclab
cd integration
./run_rgbd_validation.sh
```

界面必须显示 `DRY-RUN ONLY`。此模式会计算候选速度，但不会打开机器人命令输出。

界面按键：

- `Q` / `Esc`：退出并记录停止原因；
- `S`：保存当前快照；
- `D`：切换 RGB、深度和分屏；
- `R`：显示或隐藏被过滤的候选；
- `C`：清除可恢复的会话锁存并重新开始。

## 输出说明

每次运行会在 `integration/output/<模式>/<时间戳>/` 下生成：

- `summary.json`：总帧数及最终停止原因，最适合快速检查；
- `last_visualization.jpg`：结束前最后一帧；
- `latest_visualization.jpg`：运行时持续更新的画面；
- `decisions.csv`：每帧状态、目标、距离和速度，适合表格分析；
- `decisions.jsonl`：最完整的逐帧结构化记录；
- `manifest.json`：本次模型、配置与安全参数。

终端只需关注 `state`、`target`、`forward`、`yaw_rate`、`stop` 和 `reason`。完整数据已经
写入文件，不需要复制全部终端输出。

## 测试

从仓库根目录执行：

```bash
PYTHONPATH=navigation:. python -m unittest discover -s navigation/tests -v
PYTHONPATH=navigation:. python -m unittest discover -s integration/tests -v
PYTHONPATH=vision:navigation:. python -m unittest discover -s vision/tests -v
python -m compileall -q integration navigation/go2_navigation
bash -n integration/*.sh integration/orin/*.sh
```

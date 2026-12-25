# 返航导航与自适应起步修改记录（2026-09-20）

## 1. 现场问题与根因

### 1.1 返篮目标无法规划

早期返航把全局代价地图裁剪在拾取区，黄色篮子在该区域之外，因此出现
`Nav2 could not compute a path`。返篮现改用完整房间 `/map`，运输阶段使用独立的
`transport_boundary`，投放后的巡检仍使用 `pickup_boundary`。返篮客户端直接逐点
验证锁定路径，不再启动旧的 `task_navigation_gateway`，避免多余的导航入口。

### 1.2 原地踏步、缓慢向左漂

有两个独立原因：

1. 返航启动时调用探索暂停，空闲探索器却发布了 `/exploration/stop_requested`，
   安全节点连续发送 STOPMOVE，与 Nav2 控制命令竞争；
2. 控制器把较小的残余航向误差也当成必须原地转正；而最近的大角度返篮起步又使用
   了不适合当前负载和步态的转向参数，真机踏步、打滑并产生侧漂。

当前由 `return_navigation_pause_guard.py` 确认探索器空闲，不再发 STOPMOVE。

2026-09-20 的有人监管实测中，完整地图路径已被接受，起点到篮子目标的初始航向
约为 `175°`，但 `0.45 rad/s` 的原地转向使 Go2 持续踏步并向左漂，机器人在外层
90 秒超时取消时仍位于起点。旧 `SimpleProgressChecker` 只检查平移，缓慢侧漂会
不断被算作进展，所以控制器没有及时报告失败。

第一次修复把返航转向降为 `0.20 rad/s`，并使用 `PoseProgressChecker`。随后在
2026-09-20 的第二次有人监管实测中，程序在 15 秒内按预期报告 `Failed to make
progress`，但现场观察到 Go2 仍主要原地踏步，仅有轻微真实转动。与此同时 odom
却累计了约 `15–17°`，且 1 Hz 重规划后的角速度命令反复正负换向。这说明轮换参数
不能解决根因，而且踏步/打滑会让 odom 航向产生假进展。

现行修复采用 Nav2 官方的曲率可行规划方式，而不是项目代码手写圆弧：全局规划器从
二维 `NavFn` 换成 `SmacPlannerHybrid`，运动模型为可前进/倒车的 `REEDS_SHEPP`，最小
转弯半径 `0.45 m`。Smac 从当前 SE(2) 姿态开始生成整条返篮路径；是否倒车由安全路径
本身决定，不用硬编码一个倒车阶段；
RPP 的 `use_rotate_to_heading` 关闭，只能跟踪该曲率路径，不能把路径开头替换成原地
旋转。RPP 的 `allow_reversing` 为 `true`。完整 footprint 代价地图碰撞检查以及既有的
运输边界路径检查继续生效；规划不出安全前进曲线就失败，不会退化成原地踏步。

原有 `NavigateToPose` 行为树每 `1 Hz` 重算路径。篮子几乎正后方时，多条近似路径
可能接近等价，持续重规划仍可能换边。因此返篮客户端现在采用 Nav2 官方动作组合：
先调用一次 `ComputePathToPose`，逐点验证 Smac 路径都在运输边界内，再把这条**同一条、
锁定的路径**交给 `FollowPath`。运行中不再全局重规划；若动态障碍出现，RPP 的局部
代价地图碰撞预测和进度检查会停止任务，而不是反向修正。客户端还以 `5 Hz` 监控机器人
中心是否离开运输边界，越界立即取消 FollowPath。

### 1.3 正前方确实有障碍

碰撞检测阻止前进是正确行为。解决办法不是关闭碰撞检测，也不是让整条路径强制
倒车，而是在正式地图规划前增加一次受约束的起步处理。

## 2. 当前自适应起步流程

`return_payload_to_drop_zone.py` 从 `/scan` 读取前、左、右、后四个扇区。纯决策逻辑
位于 `return_maneuver_policy.py`，与 ROS 和真机执行解耦。

```text
前方 >= 0.75 m
  -> ComputePathToPose 让 Smac Hybrid 从当前朝向规划前进/倒车曲率路径
  -> 逐点验证运输边界
  -> FollowPath 锁定执行同一条路径，不做 1 Hz 全局重规划
  -> 全局代价地图与运输边界任一拒绝：保持不动并报错

前方 < 0.75 m
  -> 后方 >= 0.90 m：Nav2 BackUp 0.20 m，速度 0.04 m/s，然后重新规划
  -> 后方不足：停止，要求人工重新摆位
```

约束：

- 四个扇区必须都有新鲜且有效的量测；缺失数据按“未知/不允许运动”处理；
- `/scan` 订阅使用传感器 Best Effort QoS，并在 Nav2 启动后最多等待 8 秒取得新帧；
- 正无穷 `+inf` 表示量程内无障碍，按 `range_max` 使用；`NaN` 和负无穷无效；
- 正常路径由 Smac Hybrid 规划、RPP 跟踪；短退由 Nav2 BackUp 行为服务器执行；
- 自动返篮不再调用 Spin；
- 每次启动最多执行一个脱困动作；
- 普通 FollowPath 使用 `allow_reversing: true`，但仍禁止原地旋转；
- 脱困后重新从当前姿态规划到篮子，不复用旧路径；
- 真抓取返航在动作前后都复核 `READY_CARRY/PAYLOAD_HELD/POSE_CARRY`。

## 3. 其他稳定性修复

- 等待 planner、controller、behavior、BT navigator、waypoint follower、velocity
  smoother、smoother 共 7 个生命周期节点全部 ACTIVE；
- Nav2 就绪后再等待 2 秒，并复核 `map -> base` TF；
- 控制频率从 20 Hz 调整为 10 Hz，TF 容差为 0.50 秒；
- 姿态进度检查允许时间为 15 秒，平移或里程计转角任一满足即可；
- `return_motion_diagnostics.py` 每秒只读记录原始/平滑速度命令与里程计估计运动；
  踏步打滑时该偏航量不能当作物理转角；
- Wi-Fi DDS 的 `/api/sport/request` 发现等待从 5 秒增至 20 秒；
- 清理阶段保持 `FreeAvoid=OFF`，避免退出后改变遥控器手感。

## 4. 修改文件

- `integration/return_maneuver_policy.py`
- `integration/return_motion_diagnostics.py`
- `integration/return_payload_to_drop_zone.py`
- `integration/return_navigation_pause_guard.py`
- `integration/return_to_drop_navigation.launch.py`
- `integration/config/drop_return_navigation.yaml`
- `integration/config/drop_return_planner.yaml`
- `integration/config/drop_return_controller.yaml`
- `integration/run_integrated_real_task.sh`
- `integration/run_commissioning_return_only.sh`
- `integration/tests/test_sinks.py`
- `docs/REAL_ROBOT_QUICK_START_CN.md`
- `docs/INTEGRATED_REAL_ROBOT_OPERATOR_GUIDE_CN.md`

## 5. 离线验证结果

```text
bash -n: passed
python3 -m py_compile: passed
isaaclab integration test suite: 40 passed
navigation controller test suite: 14 passed
real Nav2 lifecycle configure: SmacPlannerHybrid / Reeds-Shepp loaded
isolated Nav2 controller lifecycle configure: RPP / PoseProgressChecker loaded
```

两次有人监管返篮单段均确认地图规划可接受；第二次也确认 15 秒失进展保护有效，
但证明单纯降低原地转速仍会踏步，而且 odom 会虚报偏航。2026-09-21 第一次新规划器
验收发现前进-only Dubin 掉头曲线在第 43 个采样点越过运输边界，客户端在运动前正确
拒绝。随后改为 `REEDS_SHEPP`，允许规划器按安全路径选择前进或倒车。

同日第二次有人监管、无负载运行中，Smac 生成并通过边界检查的锁定路径共 31 个采样点，
RPP 首段选择倒车曲线；控制器最终报告 `Reached the goal`。但现场确认 Go2 并未到达
黄色篮子，因此该动作结果是**定位假成功**，不能算真机验收通过。复查发现导航重启后
`map -> base` 固定在约 `(0.239, -0.101, -5.7°)`，纯规划也从该错误地图位姿开始；Go2
被任意放入巡检区后没有先设置真实初始位姿。运行日志：
`integration/output/commissioning_return_only/20260921_213219/navigation.log`。后续必须先
完成 RViz `2D Pose Estimate` 和激光/地图重合验证，再允许返篮运动。

## 6. 调研依据

- Nav2 官方 Smac 文档明确将 `SmacPlannerHybrid` 用于腿式机器人、任意非圆 footprint
  和需要曲率可行路径的机器人，并支持 `REEDS_SHEPP` 与最小转弯半径：
  <https://github.com/ros-navigation/navigation2/blob/main/nav2_smac_planner/README.md>
- Nav2 官方 RPP 文档说明控制器按曲率缩放线速度并跟踪路径；
  `rotate_to_heading_min_angle` 仅在启用 `use_rotate_to_heading` 时触发原地旋转：
  <https://github.com/ros-navigation/navigation2/blob/main/nav2_regulated_pure_pursuit_controller/README.md>
- Unitree 官方 Go2 示例的 `Move(vx, vy, vyaw)` 本身允许同时给前进速度和偏航速度，
  因而曲线行走符合 Sport API 的原生控制语义：
  <https://github.com/unitreerobotics/unitree_sdk2/blob/main/example/go2/go2_sport_client.cpp>

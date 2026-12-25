# Go2 + D1 联合真机详细操作手册

> 2026-10-08：三类各一次使用 [当前三类操作手册](../integration/docs/THREE_OBJECT_OPERATOR_GUIDE_CN.md)。新接口尚需板端部署和真机验收；下文为历史分段入口，不要混用。

当前完整拾取—投放—循环任务，请先看[统一入口操作手册](../integration/docs/MVP_REPEAT_CYCLE_CN.md)。本文保留早期分段调试及历史故障说明；不要同时运行分段入口与统一入口。

2026-10-08 更新：已记录篮旁固定开机位姿，并使静止时的激光匹配持续更新。固定起点启动时自动初始化；本文历史章节中“每次必须手动 2D Pose Estimate”的要求仅适用于从其他位置启动或定位不重合的情况。最新步骤以统一入口手册的“开机定位”部分为准。

适用仓库：`/home/liuzeqi/EAI/main/Go2_Codebase`。本手册以“一个开发机终端管理整套真机”为主线，不要求日常手工进入 Orin 或 D1 Docker。

## 1. 系统由什么组成

```text
Go2 前视 D435i -> Orin RGB-D TCP 5601 -> 开发机视觉识别
开发机视觉结果 -> UDP 5602 -> 唯一 Go2 Sport 网关 -> /api/sport/request
D1 腕部 D435i -> D1 感知与 MoveIt -> /arm/tasks/pick_object
抓取成功 -> Go2 站起 -> 有地图边界的 Nav2 -> 黄色篮子停靠位
```

三个运行环境不要混淆：

| 环境 | 典型提示符 | 路径 | 用途 |
| --- | --- | --- | --- |
| 开发机宿主机 | `liuzeqi@...$` | `/home/liuzeqi/EAI/main/Go2_Codebase` | 日常启动、状态、日志、停止 |
| Go2 Orin | `lzq@ubuntu:~$` | `/home/lzq/Project/Go2_Codebase` | 部署、板端相机、D1 容器宿主 |
| D1 Docker | `root@ubuntu:/workspace#` | `/workspace` | D1 ROS 节点和 MoveIt；日常不手工启动 |

腕部相机序列号为 `233622079350`，由 D1 栈独占。前视相机由 Orin 的 RGB-D 发送器使用。

## 2. 三种“避障/控制”不是一回事

1. **视觉跟随安全门**：检查目标、LiDAR 转向空间、D1 是否物理 STOWED。它决定自动流程能否继续。
2. **Nav2 障碍层与地图边界**：仅返篮和巡检阶段生效，通过代价地图规划，不会永久改变遥控器模式。
3. **Unitree FreeAvoid**：机器人固件内的持久模式。旧配置会在返航开始时打开，但进程退出时未关闭，因此遥控会显得延迟、转向和步态也不同。

当前修复为：返航不再自动打开 FreeAvoid；进入返航和退出返航时都会请求 `FreeAvoid=OFF`。Nav2 自己的地图边界和障碍层仍保留，并未删除任务安全检查。

返航的普通路径与“起步脱困”也彼此独立：Smac Hybrid 用 `REEDS_SHEPP` 生成可前进/
倒车的曲率路径，Regulated Pure Pursuit 只负责跟踪且禁止原地转向；只有返航刚开始
且正前方受阻时，程序才可能通过 Nav2 行为服务器执行一次碰撞检查过的短退。正常路径
是否倒车由规划结果决定，不是硬编码整条路径倒着走。

自动任务运行期间，视觉网关会持续发送 Sport 指令，居中等待时还会发送稳定用 STOPMOVE。此时不得同时用遥控器普通行走；遥控与自动控制是两个发布者，会覆盖彼此。危险时直接急停，普通退出按 `Ctrl+C`。

## 3. 无人监管规则

真机无人监管时只允许：编辑代码、查看文件、运行本地单元测试，以及在确认不接入真机 ROS 域的隔离测试。禁止执行：

- `--execute`、`--execute-return-to-drop`、`--commissioning-return-no-payload`；
- `--recover-stowed`；
- `--restore-manual-control`；
- 任何 `ros2 service call`、`ros2 action send_goal` 或 `/api/sport/request` 发布。

## 4. 每次真机运行前检查

操作员必须站在真机旁：

1. 遥控器、急停可立即操作；
2. Go2 姿态稳定，前进区、转身区、横移区和返航路径清空；
3. D1 接近 STOWED、夹爪为空、无需持续手托；
4. 机械臂工作区和黄色篮子上方清空；
5. 已停止另一套建图、Nav2、探索、Go2 网关和相机发送器；
6. 开发机执行 `ping -c 2 192.168.123.18` 能连通。

## 5. 第一次运行前：恢复正常遥控手感

仅当操作员在场、Go2 周围清空时，在**开发机终端**执行：

```bash
cd /home/liuzeqi/EAI/main/Go2_Codebase/integration
./run_integrated_real_task.sh --restore-manual-control --confirm GO2_ATTENDED
```

它仅连续三次发布幂等的 API 2048 `FreeAvoid=false`，不会发布 MOVE、STOPMOVE、站立或趴下。正常输出为：

```text
Go2 FreeAvoid OFF requested three times; no motion or posture command was sent.
```

随后用遥控器进行很小幅度的前后/转向验证。若仍延迟，先检查是否还有自动 Sport 发布者，而不是重复启动任务：

```bash
pgrep -af 'go2_sport_task_gateway|twist_bridge|frontier_explorer|return_payload'
ss -H -lun | grep 5602
```

这些是只读检查。不要使用宽泛的 `pkill`。

## 6. 一个终端的标准启动

### 6.1 先读取状态

在**开发机终端**：

```bash
cd /home/liuzeqi/EAI/main/Go2_Codebase/integration
./run_integrated_real_task.sh --status
```

若显示 `D1 STOPPED`，**先启动容器**；`--arm-status` 和 `--recover-stowed` 都不会创建容器。确认有人托稳机械臂、空夹爪、线缆/回收路径清空及急停可用后，在开发机运行：

```bash
ssh lzq@192.168.123.18 /home/lzq/Project/Go2_Codebase/integration/manage_go2_board_services.sh start --confirm REAL_ROBOT_READY --d1-only
```

启动可能自动调整关节。若报“D1 Actions 已启动但不是 STOWED”，容器仍在运行，可以继续下面的显式恢复；不要重复创建容器。启动失败且容器不存在时先检查板端日志。

```bash
./run_integrated_real_task.sh --arm-status
```

空夹爪启动条件为：`state: 1`、`payload_state: 0`、`canonical_pose: 0`。

若 D1 不是 STOWED，只有完成现场安全检查后才执行：

```bash
./run_integrated_real_task.sh --recover-stowed --confirm STOWED_MOVE
```

### 6.2 先验证整条流程但不抓物

```bash
./run_integrated_real_task.sh --commissioning-return-no-payload
```

这个模式会真实移动 Go2，但跳过 D1 Action。它验证：识别、靠近、转身、横移、趴下、站起、地图返篮、巡检重入和边界内巡检。日志中会明确显示 `COMMISSIONING NO-PAYLOAD`，不会伪造机械臂已持物，也不会开夹爪。

### 6.3 真实抓取

只抓取并保持：

```bash
./run_integrated_real_task.sh --execute
```

抓取成功后返回黄色篮子并保持夹持：

**当前暂停执行返篮（2026-09-23）：**原右侧点已弃用；新的正面预停靠点只是定位候选，返篮客户端会在发送运动前拒绝。先完成定位稳定性、plan-only 路径和有人监管到位验证，不要手改验证标记。

```bash
./run_integrated_real_task.sh --execute-return-to-drop
```

当前真实模式不会自动松爪。必须先完成站姿投放 plan-only 和首次有人看护的投放验收。

2026-09-27 已验证空载 `x=0.70 m` 前伸—张爪—回 STOWED，且操作员确认站位和前伸位置合适。
载物状态尚未完成同目标的无运动规划与实物投放验收。新单轮入口
`--execute-pick-to-front-drop --confirm SUPERVISED_FRONT_DROP` 已把真实抓取、地图返篮、
视觉停靠和固定前伸投放串起来，但启动前会检查：地图预停靠点须标为
`front_approach_nav_verified`，载物投放须标为 `loaded_real_drop_verified` 且
`standing_drop.enabled: true`。当前两个条件均不满足，因此入口会在抓取前安全拒绝。
不要手改这些标记来绕过实际验收。该入口完成单次投放后停机，**尚不会自动继续巡检或第二次抓取**。

`--execute-cycle-to-patrol --confirm SUPERVISED_CYCLE_TO_PATROL` 是新增的有门禁入口：
在上述单轮真实投放完成、D1 再次报告 STOWED/EMPTY 后，低速返回巡检区并请求启动
有边界的巡检。它与单轮入口使用相同的两项实机验收门禁，因此**当前也不能运行**。
巡检期间不会自动把下一个视觉目标交接给抓取网关；发现下一件垃圾后的第二轮闭环尚待实现与验收。

### 6.4 已经站立时，只验证地图返篮

这个入口用于跳过视觉、趴下和 D1 抓取，仅验证返篮。它的现场前提与命令中的
确认词同样重要：Go2 必须已经站稳、夹爪没有负载、操作员在旁、路径清空，并已经运行及人工对齐 `front_basket_localization.launch.py`；不要同时运行其他定位或运动栈。此入口仅用于候选点首次受监护验收。

```bash
./run_integrated_real_task.sh \
  --commissioning-return-only \
  --confirm GO2_STANDING_NO_PAYLOAD \
  --use-existing-localization
```

它不会自动把趴下的 Go2 站起来。Go2 趴下时运行这个入口属于错误操作，应先停止，
由操作员按既定姿态流程处理，不能依靠脚本猜测当前姿态。

## 7. 一次任务内部发生什么

当前返篮及后续巡检重入仍是待验收流程，不要把下表当作已可连续运行的真机操作说明。正面预停靠记录和门禁见 [2026-09-23 记录](../integration/docs/front_basket_staging_20260923.md)。

| 阶段 | 动作 | 软件门禁 |
| --- | --- | --- |
| 识别与对准 | 找黄色立方体，居中稳定 3 秒 | RGB-D 有效、目标连续 |
| 最终接近 | 前进 `0.20 m` | D1 状态为 STOWED/EMPTY，真实 Joint0..5 在 STOWED 容差内 |
| 侧向布置 | 视觉和 LiDAR 选方向，转约 `97°` | 转向扫掠区满足阈值 |
| 抓取空间 | 向物体侧横移 `0.18 m`，再前进 `0.10 m` | 里程计漂移和超时受限 |
| 机械臂交接 | Go2 趴稳，D1 自动观察和抓取 | 只有 `READY_CARRY/PAYLOAD_HELD` 才算成功 |
| 运输 | Go2 站起，停止视觉网关，再启动 Nav2 | 任何时刻只有一个运动控制者 |
| 返篮 | 候选 `map=(-1.750, 0.410, -86°)`，当前禁用 | 里程计航向依赖激光修正，路径与现场到位待验证 |
| 巡检重入 | 联调模式回 `(-1.10, 0.10, 10.55°)` | 只在拾取区域边界内巡检 |

无限循环“巡检发现新垃圾 -> 暂停 Nav2 -> 再抓取”尚未正式验收。当前联调完成的是一轮流程后重新进入边界巡检，不应描述为无限自主捡取已经完成。

### 7.1 返篮起步为什么不再只会原地踏步

返篮客户端在发布篮子目标前，等待所有 7 个 Nav2 生命周期节点进入 ACTIVE，
再等待定位 TF 和代价地图稳定。之后读取 `/scan` 的前、左、右、后四个扇区：

| 条件 | 决策 |
| --- | --- |
| 前方至少 `0.75 m` | Smac Hybrid 从当前 SE(2) 姿态规划可前进/倒车曲率路径 |
| 前方不足、后方至少 `0.90 m` | 行为服务器碰撞检查通过后，以 `0.04 m/s` 短退 `0.20 m`，再重新规划 |
| 前方不足且后方也不足 | 拒绝运动，要求人工调整 |
| 任一扇区无有效数据 | 拒绝运动，不用未知空间授权移动 |
| 曲率路径越过运输边界或代价地图无法规划 | 保持不动并报告规划/边界失败 |

每次启动最多执行一次短退，不会连续倒车。短退完成后才发布地图目标，Nav2 会从
新姿态重新规划。自动返篮不再调用 Spin：真机已证明原地 Spin 会踏步和漂移。

返航专用参数为：线速度上限 `0.08 m/s`、转向上限 `0.20 rad/s`。全局规划器为
`SmacPlannerHybrid`，使用 `REEDS_SHEPP` 模型和 `0.45 m` 最小转弯半径；RPP 的
`use_rotate_to_heading` 为 `false`、`allow_reversing` 为 `true`。因此初始航向差较大
时可由规划器选择连续前进或倒车曲线，但不能先原地转。碰撞预测、完整矩形 footprint、
全局/局部代价地图和运输边界全部保留。

执行方式也从“`NavigateToPose` 每秒重规划”改为“单次 `ComputePathToPose` + 锁定
`FollowPath`”：先逐点确认 Smac 路径位于运输边界内，再执行同一条路径。这样目标
接近正后方时不会在近似等价的左、右路线之间反复切换。动态障碍出现时局部碰撞预测
会让任务停止，不会通过反向全局重规划绕过。

`/scan` 使用雷达传感器的 Best Effort QoS，返篮客户端最多等待 8 秒让启动阶段的
旧点云退出并得到新帧。正无穷 `+inf` 是 LaserScan 的正常“量程内未发现障碍”
表达，按 `range_max` 使用；`NaN`、负无穷、低于雷达最小量程的数据仍拒绝。

控制器现使用 `PoseProgressChecker`，而不是只看平移的
`SimpleProgressChecker`。检查门限是：15 秒内 odom 平移至少 `0.20 m`，或 odom
转动至少 `0.10 rad`。它能让完全无进展更快失败，但不能证明机身真的转过相同角度：
踏步打滑时 odom 也会累计假偏航。因此现场观察优先，根本修复是避免大角度原地转。

返航导航还会启动只读诊断节点。`navigation.log` 中每秒一条：

```text
RETURN_DIAG raw=(vx=...,wz=...) smooth=(vx=...,wz=...)
            measured=(vx=...,vy=...,wz=...) delta=(x=...,y=...,yaw=...deg)
```

`raw` 是控制器原始命令，`smooth` 是速度平滑后的命令，`measured` 和 `delta` 是
里程计估计结果，不是外部测量的物理真值。该节点不创建任何 publisher，不能控制 Go2。

### 7.2 地图和边界的职责

- 全局规划使用完整房间地图 `/map`，所以能从拾取区规划到黄色篮子；
- `transport_boundary` 限制“携物返篮”可走的范围；
- `pickup_boundary` 只限制投放后的巡检范围；
- 暂停一个本来就未运行的探索器时，`return_navigation_pause_guard.py` 只确认空闲，
  不再误发 STOPMOVE 与 Nav2 抢控制权。

## 8. D1 关节反馈修复

### 8.1 报错原因

报错：

```text
arm_joint_feedback_unavailable_before_final_forward
```

不是碰撞，也不是目标识别问题。板端管理器复用了更新前启动的 D1 进程：该进程发布旧 `/joint_states`，而新版网关只等待 `/d1/joint_states`，所以 STOWED 物理安全门没有数据。

### 8.2 当前兼容方式

网关同时订阅正式话题 `/d1/joint_states` 和兼容话题 `/joint_states`。兼容回调必须在同一条消息里找到完整 `Joint0..Joint5`，否则直接丢弃。因此 Go2 的腿部关节消息不会通过检查。安全门仍然计算机械臂与 canonical STOWED 的最大关节误差，没有被绕过。

日志含义：

```text
D1 physical joint feedback acquired from /d1/joint_states
```

表示正式合同正常；

```text
D1 physical joint feedback acquired from legacy topic /joint_states
```

表示联调可继续，但真实抓取前要安全重启 D1。板端启动器也会打印 `D1 JOINT FEEDBACK READY` 或明确警告旧运行时。

## 9. D1 安全重启（只在操作员在场时）

先确认机械臂 `1 / 0 / 0`，然后在**开发机终端**：

```bash
cd /home/liuzeqi/EAI/main/Go2_Codebase/integration
./run_integrated_real_task.sh --stop-board --confirm SAFE_TO_STOP_D1
```

下一次运行第 6 节任一模式时，单终端入口会重新启动 D1。若板端源码变过但 colcon 产品尚未更新，先按照项目部署文档在 Orin 的 `manipulation/` 下运行官方构建入口：

```bash
ssh lzq@192.168.123.18
cd /home/lzq/Project/Go2_Codebase/manipulation
./deploy/install_d1_runtime_env.sh --skip-tests
```

构建期间不要运行真机任务。完成后退出 SSH，仍从开发机单终端入口启动。

## 10. 停止与接管

正常中止：主终端按一次 `Ctrl+C`。等待：

```text
Local motion processes stopped. D1 remains running for state inspection/recovery.
```

清理顺序是：停止视觉 -> 停止 Sport 网关 -> 请求 FreeAvoid OFF -> 停止返航导航 -> 停止前视相机发送器。D1 留在运行状态供检查。

若清理提示 FreeAvoid 恢复失败，操作员保持在场并执行：

```bash
./run_integrated_real_task.sh --restore-manual-control --confirm GO2_ATTENDED
```

只有 `--arm-status` 为 `1 / 0 / 0` 时才可停止 D1：

```bash
./run_integrated_real_task.sh --stop-board --confirm SAFE_TO_STOP_D1
```

## 11. 常见故障表

| 输出 | 原因 | 操作 |
| --- | --- | --- |
| `UDP 127.0.0.1:5602 is already occupied` | 旧 Go2 网关仍在 | 不启动第二套；先找到旧任务终端并 `Ctrl+C`。 |
| `bind failed: Address already in use` 或 TCP 5601 占用 | 旧前相机发送器残留 | 管理器只会核验并停止本项目精确二进制；若提示 unknown process，查看 `--status`/`--board-logs`，不要盲目杀进程。 |
| `arm_joint_feedback_unavailable...` | 旧 D1 话题合同或 D1 未运行 | 看第 8 节；不要删除 STOWED 检查。 |
| `arm_not_physically_stowed` | 真关节位置超过 2° 容差 | 停止任务，现场托稳后执行 STOWED 恢复。 |
| `target detection timed out` | 腕部视角没有稳定目标或感知超时 | Go2 保持趴下，检查腕部 RGB-D、目标位置和 D1 日志。 |
| `fresh synchronized wrist RGB-D frame is unavailable` | 彩色/深度时间戳配对失败 | 检查腕部相机枚举、帧率、USB 链路；不要反复发抓取。 |
| 遥控延迟或步态变化 | 自动 Sport 发布者仍在，或 FreeAvoid 遗留 ON | `Ctrl+C`，等待清理；操作员在场时执行 FreeAvoid OFF 恢复。 |
| `Adaptive start refused: fresh 360-degree LiDAR...` | `/scan` 超过 1 秒未更新，或前后左右某个扇区没有有效量测 | 不会运动；检查雷达、话题和遮挡，不能把未知区域当作空地。 |
| `Adaptive start stopped: the single checked turn...` | 小转向完成，但新的前方空间仍不足 | 不会继续倒车；人工观察并重新摆位后再启动。 |
| `Failed to make progress` | 15 秒内没有达到 `0.20 m` 平移且没有达到 `0.10 rad` 转角，可能是踏步、打滑或实障碍 | `Ctrl+C` 停止，检查 `navigation.log` 的 `RETURN_DIAG`；不要简单全局启用倒车。 |
| `Unable to discover a subscriber on /api/sport/request` | Wi-Fi DDS 刚启动，发现过程尚未完成，或 Go2 通信链路不通 | 当前恢复脚本会等待 20 秒；仍失败就停止，不发送动作，检查 Wi-Fi、CycloneDDS 网卡和板端服务。 |
| `Nav2 could not compute a path` | 地图定位、起终点或边界/代价地图不允许形成路径 | 检查 `/map`、定位和目标；返篮必须使用完整地图而非裁剪后的巡检地图。 |
| lifecycle 或 `map-to-base TF` 超时 | Nav2 节点尚未全部 ACTIVE，或定位链未稳定 | 等待定位恢复后重新启动；客户端不会抢跑发送目标。 |

查看日志：

```bash
./run_integrated_real_task.sh --board-logs
```

本轮任务本地日志位于：

```text
/home/liuzeqi/EAI/main/Go2_Codebase/integration/output/integrated_supervisor/<时间戳>/
```

## 12. 站姿投放 plan-only

仅在真实抓取成功、`READY_CARRY/PAYLOAD_HELD`、Go2 已在篮子旁站稳时进行。进入 D1 容器后调用：

```bash
ros2 service call /arm/tasks/plan_drop d1_interfaces/srv/PlanDrop \
  "{target: {header: {frame_id: base_link}, point: {x: <x>, y: <y>, z: <z>}}}"
```

`feasible: true` 只表示携物到释放点和释放后回 STOWED 的轨迹可规划；不会运动，也不会开夹爪。黄色篮子约 `40 x 28 x 23 cm`，首次真实投放必须有人看护并保留急停。

## 13. 本次修改的验证范围

已在开发机本地完成：Shell 语法检查、Python 字节码编译、40 项集成测试和
14 项导航测试。自适应起步策略覆盖“直接规划、单次短退、安全停止、无效数据关闭”
分支；配置契约额外检查 Smac Hybrid、REEDS_SHEPP、最小转弯半径、禁止
RPP 原地转向并允许规划路径按需倒车。

有人监管的两次返航诊断已经确认完整地图能够接受路径。第一次在 `0.45 rad/s` 下
持续踏步左漂，90 秒后超时；第二次降到 `0.20 rad/s` 并启用姿态进度检查后，15 秒
便正确报告 `Failed to make progress`，但现场仍仅有轻微转动。第二次日志的 odom
累计约 `15–17°`，与现场不符，而且 1 Hz 重规划后的角速度命令正负交替。

因此最新源码已按 Nav2 官方面向腿式/曲率受限机器人的做法，改用 Smac Hybrid
REEDS_SHEPP 整路径并关闭 RPP 原地转向。2026-09-21 一次运行虽由控制器报告到达，
但现场确认没有到达篮子；导航重启后错误地把任意摆放的 Go2 定位在默认地图位姿。
该结果是定位假成功，不算真机验收。返篮前必须用 RViz `2D Pose Estimate` 设置真实
初始位置并确认激光与墙体重合。

相关文档：

- [快速操作页](REAL_ROBOT_QUICK_START_CN.md)
- [本次故障与修复记录](../integration/docs/manual_control_and_joint_feedback_fix_20260920.md)
- [返航导航与自适应起步修改记录](../integration/docs/return_navigation_fix_20260920.md)
- [固定投放与连续巡检设计](../integration/docs/fixed_drop_continuous_patrol_mvp_CN.md)
- [Chat 模式交接提示词](CHAT_HANDOFF_PROMPT_CN.md)

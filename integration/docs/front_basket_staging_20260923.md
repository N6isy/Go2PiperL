# 篮子正面预停靠点记录（2026-09-23）

## 最新结论：尚未通过真机到达验收

### 后续只读排查：独立避障服务仍开启

操作者随后授权一次临时关闭避障、最多 1 秒/0.10 m/s 的对照测试。实测读取原状态 true、设置 false 后读回确认成功；倒计时后进入测试循环，但触发 `feedback lost or unhealthy during motion`，自动中止并执行 STOPMOVE；最后恢复 true 并读回确认成功。日志 `/tmp/go2_avoidance_probe_20260923.log`。该轮未打印触发瞬间的反馈年龄/错误码/姿态，不能事后认定为网络丢帧或机体失稳；后续已补充异常快照记录，未自动重复运动测试。中止后只读状态为 error_code=0、roll≈0.023 rad、pitch≈-0.023 rad，不能用恢复后的状态反推瞬间原因。本轮属于**测试中止、结果不充分**，不是避障根因已确认，也不是返篮成功。

操作者确认没有手机 App，只有实体遥控器，不再把 App 占用作为排查方向。新增 `inspect_go2_control_state.py`，仅允许官方 SDK 的三个 getter，不含运动、开关 setter 或释放运动服务操作。给请求/响应端留出 3 秒发现时间后，三个只读查询均得到匹配回复：

- `motion_switcher.CheckMode`：`code=0, {"form":"0","name":"normal"}`。
- `obstacles_avoid.SwitchGet`：`code=0, {"enable":true}`。
- `robot_state.ServiceList`：返回完整列表。未未经核定地将其数字 status 解释为进程开关。

同轮被动监听 10 秒，Sport 请求仅出现 27 次 API 1034 / `["economicGait"]` 查询，未观察到 MOVE/STOPMOVE 竞争。当前电量 97%，与上轮 26% 不同，旧运动测试不能代表当前设备状态；实体遥控器话题未采到数据，不能据此认定遥控器断连。

重要缺口：`restore_go2_manual_control.py` 只是发送 Sport API 2048 `FreeAvoid(false)`，没有读回独立的避障服务状态。官方避障示例先 `SwitchGet/Set`，再使用 `UseRemoteCommandFromApi` 和该服务自己的 Move；与当前直接 Sport MOVE 不是同一入口。避障 `enable=true` 是已确认事实，但尚未通过开关对照证明它导致本机 Sport MOVE 无运动；也不能从当前状态反推此前 OFF 请求是否成功或重启是否重置状态。

本轮未发送 MOVE、STOPMOVE、SwitchSet、SwitchJoystick 或任何模式切换。下一步需要有人监督的受控对照，而不是直接改返篮速度：先确认当前基线，再仅改变一个控制开关，读回验证，短距离运动后停止并恢复原设置。关闭避障或改变输入源需要明确授权；不得为了排查直接关闭实体遥控器。

只读复查命令（已加载 Go2 ROS 环境的开发机终端）：

```bash
cd /home/liuzeqi/EAI/main/Go2_Codebase/integration
/usr/bin/python3 ./inspect_go2_control_state.py
```

修正直连诊断的发送节拍后，再测 `0.10 m/s × 1 秒`：实际发送 18 条 MOVE，按唯一请求 ID 匹配到 18 条状态码 0 的回复；里程计前向位移约 0 m，横向 -0.001 m。操作者确认完全没动。测试结束已发送 STOPMOVE。原诊断把 `spin_once(timeout=0.05)` 当作节拍限制，这是错误的：回调就绪会立即返回。现已用单调时钟限制 20 Hz，并拒绝使用超过 0.5 秒未更新的运动状态。

状态码 0 仅说明接口回复，并非真实位移；当前不能宣称返篮已打通，也不能据此归咎于 Nav2。开发板只读进程检查未发现我们遗留的运动控制程序；`MotionSwitcher.CheckMode` 查询未收到匹配回复，不能据此推断或修改控制模式。当前遥控器原始字段全零，也不足以证明手机 App 没有占用控制。没有关闭遥控器、释放运动控制服务或自动切换步态。

代码调整：

- 空载验收入口改为显式 `--use-existing-localization` 参数，替代旧的环境变量；保留已对齐定位，不重新设为建图原点。快速手册和详细手册同步更新。
- 清理时先停止本次导航进程，再请求原有的 FreeAvoid OFF 恢复流程。
- FollowPath 成功后复查新鲜地图位姿：位置误差不超过 0.25 m、航向误差不超过 0.30 rad。否则返回 `arrival_unverified`；地图到达仍不代表视觉停靠或机械臂投放成功。

待完成：确认手机 App/遥控控制状态，查清外部 MOVE 不产生运动的原因；之后在地图内多个可达起点/朝向实测返篮。地图外、未定位、无安全通路等情况不属于“任意起点可返篮”的承诺范围。候选目标继续保持未验收标记，不自动松爪。

## 现场与记录

- Go2 站立，黄色篮子位于前置相机可见的正前方；操作者已在 RViz 中设置实际位姿，并确认激光与 `trash_room_v1` 地图重合。
- 仅运行 `go2_slamtoolbox.launch.py scene_mode:=localization`，没有启动 Nav2 目标或机械臂动作。
- 只读 `map -> base` 采样的平移从约 `(-1.698, 0.346)` 变化到 `(-1.709, 0.354)` m；地图栅格中 `(-1.708, 0.354)` 为可通行区域，距最近已标记障碍约 `0.58 m`。
- 航向从约 `-87.2°` 漂到 `-82.1°`；分解 TF 后发现 `map -> odom` 基本不变、`odom -> base` 的航向继续变化。Go2 上报的偏航速度也不为零。因此当前航向**尚未通过静止稳定性验收**。

2026-09-23 重新标定后，激光匹配一次将 `map -> base` 从约 `(-1.700, 0.265, -85.7°)` 修正到 `(-1.710, 0.246, -89.1°)`。多次手动对齐和激光修正的横向记录约在 `y=0.25..0.35 m`。配置中以 `(-1.700, 0.300, -90°)` 保存**正面预停靠候选区域的代表点**，不是毫米级实测停车位。原目标 `(-1.878, 0.163, 10.55°)` 仅在此留档，不再作为运行目标。`validation` 保持为 `front_approach_candidate_pending_nav_verification`；返篮客户端只接受 `front_approach_nav_verified`，所以当前真实返篮会在发送运动前拒绝，不能把候选点误认为验收成功。

再次人工标定后的只读复查：`/scan` 有 1 个发布者，约 `4.0 Hz`；静止期间 `map -> base` 从约 `(-1.686, 0.237, -84.4°)` 漂到 `(-1.687, 0.237, -84.1°)`，下一次激光匹配跳回约 `(-1.697, 0.218, -90.0°)`，随后又在约 7 秒内缓慢漂到 `-88.8°`。这证明扫描输入和匹配修正已恢复，但机身航向读数仍会在两次匹配之间漂移；不能仅凭一次 RViz 对齐就解除返篮运动门禁。候选点的 `y=0.300 m` 是宽松预停靠区域代表值，不应根据这次短时 TF 跳变直接改成 `0.218 m`。

## 激光定位输入修复

旧 `go2_pointcloud_process.launch.py` 使用 30 帧累积点云、每秒重发 50 次；转换器实测只输出约 8 Hz，持续报 TF 消息队列满，之后以 DDS 断言退出。此时 `/scan` 发布者为零，`map -> odom` 停在旧时间戳，而原累积器仍以 50 Hz 重发旧点云，掩盖了数据链已经断开的事实。原始 `/utlidar/cloud_deskewed` 约 14 Hz，且其时钟与开发机约有两分钟偏差。

新增无运动定位入口：

```bash
cd /home/liuzeqi/EAI/main/Go2_Codebase/integration
set +u
source /home/liuzeqi/EAI/go2/go2_ros2_nav/setup_go2_nav.sh
set -u
ros2 launch ./front_basket_localization.launch.py
```

它只在收到新的原始点云后，以本机接收时间戳把最近 12 帧合并并最多 4 Hz 发布；缺少新帧就停止发布，不伪装为活数据。输出 QoS 与现有激光转换器匹配，转换器不再吃 50 Hz 的重复大点云。实测 `/scan` 持续约 4 Hz；离线合并与过期定位门禁测试共 6 项通过。新入口仍需长时间稳定性验证，不能因此把返篮标记改为已验收。

返篮客户端还新增了 `map -> odom` 与 `odom -> base` 各自时间戳的新鲜度检查。不能再只因 TF 缓存里存在旧位姿就启动导航；运动中任一定位 TF 超过 2 秒未刷新也会取消目标。

## 后续验收顺序

2026-09-23 已把真实返篮 launch 的旧点云累积定位入口换成上述新鲜点云入口。另有独立的 `return_plan_only.launch.py`：仅启动 Nav2 `planner_server` 和它的 lifecycle manager，不启动 controller、Twist Bridge、Sport 网关或机械臂。保持当前定位/RViz 终端运行时，在新终端执行：

```bash
export UNITREE_NET_IFACE=wlp4s0 ROS_DOMAIN_ID=0
set +u
source /home/liuzeqi/EAI/go2/go2_ros2_nav/setup_go2_nav.sh
set -u
cd /home/liuzeqi/EAI/main/Go2_Codebase/integration
ros2 launch ./return_plan_only.launch.py
```

再开一个终端，设置相同环境后运行 `/usr/bin/python3 ./check_return_plan_only.py`。它读取尚未解锁的候选点，以巡检区入口作为虚拟起点，只调用 `/compute_path_to_pose`，检查每个路径采样点是否在运输边界内，**绝不调用 `/follow_path`**。可用 `--start X Y YAW_DEG` 检查其他虚拟起点。完成后在 planner 终端按 Ctrl+C；定位/RViz 终端可保留。

本次现有定位下，三个虚拟起点的 plan-only 结果：`(-1.10,0.10,10.55°)` → 13 点/0.82 m；`(-0.50,-1.00,90°)` → 33 点/2.41 m；`(0,-2.00,0°)` → 53 点/3.93 m。均规划成功且中心轨迹采样点在运输边界内。这里只验证规划器对当时地图/代价地图的回答，不验证整机轮廓沿途净空、实时避障、站姿载物稳定性、实际终点误差或篮子在前置相机内可见；返篮配置仍为 `front_approach_candidate_pending_nav_verification`，真实返篮继续禁止。

操作者用遥控器将空载 Go2 移到巡检区后，只读定位约为 `(-0.68, 0.68, -125°)`。从这个实际起点附近再次 plan-only：20 个采样点、约 `1.34 m`，中心路径仍在运输边界内。为准备首次低速到达验收，返篮 launch 增加 `use_existing_localization:=true`，此时不再启动第二个 slam_toolbox、雷达转换器或驱动，保留已经用 RViz 对齐的定位。独立空载验收入口必须显式设置 `GO2_USE_EXISTING_LOCALIZATION=true`，并显式传 `--commissioning-accept-candidate`；它**不会**把候选点升级为正式返篮点，也不会让持物模式绕过验证。验收入口禁用了自动倒车起步，且要求恰好一个持续更新的 `/scan` 发布者；扫描或定位 TF 失效时取消导航。代码与无运动路径测试已完成，真实到位结果仍待现场验收。

首次空载低速到达验收结果（`output/commissioning_return_only/20260923_151452/navigation.log`）：锁定 Smac 路径 20 点；Nav2 连续要求 `vx=+0.060 m/s, wz≈-0.150 rad/s`，平滑输出一致，但 15 秒内里程计平移仅约 1 cm，控制器因 `Failed to make progress` 中止。现场确认 Go2 **完全没动**，而程序退出后遥控器轻微前进正常。此结果不能算返篮到达；当前应检查 Nav2→Twist Bridge→Sport MOVE 的发出量与回复，及控制模式是否拒绝执行。`/api/sport/request` 上另有板端裸 DDS 发布者，静止时采样到 API 1034 查询 `economicGait`；仅凭发布者数量不能认定它们在发送竞争的 MOVE/STOPMOVE。已为下一次受控诊断增加只读 Sport MOVE/STOPMOVE 数量及 MOVE 回复状态记录，暂不重复整段返篮。

随后按现场授权进行一次独立直连诊断：直接对 `/api/sport/request` 连续 1 秒发送 `MOVE(x=+0.10,y=0,z=0)`，末尾发送 STOPMOVE；反馈前向位移约 `-0.001 m`、横向约 `-0.002 m`，现场无有效前进。这个测试绕过了 Nav2、速度平滑器和 Twist Bridge，因此它们不是唯一原因。订阅器看到的 MOVE 回复状态码全为 0，但这些回复属于共享话题的**所有发布端**，目前未按请求 ID 关联，不能声称本次命令被 Go2 接收并执行。只读状态为 `mode=1, gait_type=1`；其具体控制权含义尚未核定。后续必须先查清 Sport 请求身份/控制权和最小可执行速度，不应仅调高 Nav2 速度后重复整段导航。

1. Go2 静止时复查机体偏航和 `map -> base` 稳定性；必要时处理机载里程计航向漂移或重新定位。
2. 已完成仅规划模式的三个代表起点测试；后续仍须核查运输围栏相对于完整机器人轮廓的余量、代价地图动态障碍和目标朝向，不发送 `FollowPath`。
3. 有人监管、空载低速到达一次，现场确认黄色篮子进入前置相机且有足够空间继续视觉停靠；完成后才把验证标记改为 `front_approach_nav_verified`。
4. 切换运动控制权，运行已有的黄色篮子连续视觉停靠，到前沿深度 `<=0.24 m` 锁存停车。Nav2 与视觉停靠不得同时发布 Sport 命令。
5. 站姿、携物状态下执行固定伸臂姿态的无释放/只规划验证，确认腕部、夹爪、携物及篮沿间隙，再执行一次受监护真实投放；空载收臂后进入巡检。固定关节姿态尚未测定，当前**不允许自动张爪**。

固定开机点可以是最初建图时的实体位置，但不可假定其地图坐标为 `(0,0,0)`。必须另行在该实体标记处定位并记录对应的 `map` 位姿，才可用于每次开机自动初始化。

# Go2 + D1 固定投放区连续巡检 MVP 设计

日期：2026-09-14

## 0. 已完成的真机基线

2026-09-14 已完成一次有人值守的右侧篮子过渡投放，作为后续地图闭环的
已知可用回退方案：

- Go2 姿态：趴下并保持静止；
- D1 起始状态：`READY_CARRY / PAYLOAD_HELD / CARRY`；
- 黄色篮子：机械臂右侧约 `0.40 m`，篮内为空；
- `DropObject` 目标：`base_link (x=0.00, y=-0.40, z=-0.20)`；
- 实际选中释放位姿：约 `(0.005, -0.378, 0.035) m`，yaw 候选偏移 `30 deg`；
- Action：`SUCCEEDED`，实物确认黄色立方体落入篮内；
- 结束状态：`READY_STOWED / PAYLOAD_EMPTY / STOWED`。

因此，站姿投放尚未验证时，系统必须保留上述趴姿右侧投放作为安全回退，不能把
“站姿理论可达”写成“真机已验证”。

## 1. 目标与边界

最小版本完成一条可重复闭环：

```text
加载房间地图并完成定位
  -> 搜索并接近垃圾
  -> 转身、横移、前移、趴下
  -> D1 自动抓取并保持 CARRY
  -> 仅在 READY_CARRY + PAYLOAD_HELD 后让 Go2 站立
  -> 通过 Nav2 前往地图中的固定投放准备位
  -> Go2 保持站立并等待机身稳定
  -> D1 自动投放并返回 STOWED
  -> 仅在 READY_STOWED + PAYLOAD_EMPTY 后让 Go2 站立
  -> 返回巡检恢复位，清除本轮目标并重新搜索
```

MVP 的巡检和往返投放复用已经验证过的 SLAM Toolbox、Nav2 和 LiDAR 避障。
机械臂抓取前最后一段视觉接近仍使用现有专用网关；Nav2 与该网关必须通过
暂停、取消和零速度确认明确交接控制权，绝不允许同时输出运动命令。

## 2. 坐标与固定投放区

现场决定使用当前房间的持久化地图，投放准备位固定在 `map` 坐标系：

1. 使用 Go2 雷达建立当前房间地图并保存 SLAM Toolbox pose graph；新场景使用
   独立名称 `trash_room_v1`，不要覆盖已有 `go2_test_scene`；
2. 黄色篮子在建图前放到最终位置，建图和运行期间不再移动；
3. 在 RViz 地图上记录篮子旁边的 Go2 投放准备位 `x/y/yaw`；
4. 将空旷区域保存为固定巡检边界；
5. 每次重启后在 RViz 完成初始定位，投放位和巡检区即可继续使用。

现有 `/home/liuzeqi/EAI/go2/go2_ros2_nav` 已具备 SLAM Toolbox 持久化场景、
Nav2、安全单目标网关和固定四点覆盖巡检。任务层应通过
`/go2/navigation/goal` 请求导航，不能绕过安全网关直接抢占 `/cmd_vel`。

投放准备位不是垃圾桶中心。它描述 Go2 机身在世界中的位姿；到位后垃圾桶底部
中心还需要在 D1 `base_link` 中落在经过标定的目标点附近。建议第一版让桶位于
D1 右侧，并把底部中心保持在约 0.35--0.45 m 的水平距离。精确 `x/y/z` 必须通过
一次空夹爪 plan-only 和一次有人值守的低风险投放标定得到，不能凭照片猜测。

## 3. 单一控制权

整个任务始终只有一个运动控制链拥有 Go2：

- 地图巡检和往返投放由 Nav2 的 `/cmd_vel` 控制链负责；
- 发现垃圾后先暂停巡检、取消 Nav2 目标并确认零速度，再交给视觉接近网关；
- 抓取完成后关闭视觉运动输出，再把控制权交回 Nav2；
- D1 Pick/Drop 使用独立 FastDDS 子进程，只发送机械臂 Action，不发布 Go2 速度；
- 任一阶段超时、感知丢失、LiDAR 低于紧急净空或状态不一致都会锁停。

最终操作入口仍为一个终端：

```bash
./integration/run_integrated_real_task.sh --continuous \
  --mission-config integration/config/real_mission.local.yaml
```

该入口负责板端 D1、前相机流、本地视觉、Go2 网关和 Action 子进程的生命周期。

## 4. 建议状态机

| 状态 | 允许的主要输出 | 成功条件 | 失败行为 |
|---|---|---|---|
| `SEARCH_PICK_TARGET` | 低速原地搜索 | 找到允许类别 | 停车等待或继续有限扫描 |
| `STAGE_FOR_PICK` | 接近/转身/横移/前移 | Go2 趴稳 | 净空不足立即锁停 |
| `PICKING` | Go2 零速度，D1 Pick | `READY_CARRY + HELD` | 保持趴下、禁止自动重试 |
| `STAND_WITH_PAYLOAD` | StandUp | 姿态稳定 | 停车并保持夹持 |
| `TRANSPORT_TO_DROP` | 闭环转向/前进 | 到达投放准备位 | 障碍、里程计失效即锁停 |
| `SETTLE_FOR_DROP` | 零速度、保持站立 | 站稳并静置 | 不发送 Drop |
| `DROPPING` | Go2 零速度，D1 Drop | `READY_STOWED + EMPTY` | 保持当前姿态，不断电 |
| `STAND_EMPTY` | StandUp | 姿态稳定 | 锁停 |
| `RETURN_TO_PATROL` | 固定路线闭环运动 | 到巡检恢复位 | 锁停 |
| `RESET_TARGET_TRACKER` | 零速度 | 清除旧目标和停止锁存 | 失败则不进入下一轮 |

## 5. 固定路线 MVP

配置文件应显式包含：

```yaml
mission:
  maximum_cycles: 0              # 0 表示一直运行，直到 Ctrl+C
  no_target_scan_limit: 3
  map_frame: map

drop_zone:
  staging_pose: {}                # map 中篮子旁的 Go2 x_m/y_m/yaw_deg
  bin_target_base_link: {}        # D1 使用的桶底中心 x_m/y_m/z_m
  bin_rim_height_m: 0.23
  release_clearance_m: 0.08
  standing_settle_s: 3.0

patrol:
  boundary_file: /home/liuzeqi/EAI/go2/config/exploration_boundary.json
  ignore_drop_zone_radius_m: 0.8
```

巡检和运输通过现有 `/go2/navigation/goal` 与 frontier explorer 执行，并检查：

- 里程计新鲜度和最大允许偏差；
- LiDAR 前向/转向扫掠净空；
- 最大速度、最大角速度、单段超时和整轮超时；
- 持物运输期间 D1 状态始终为 `READY_CARRY/HELD`。

## 6. 自动投放握手

新增 `d1_drop_action_worker.py`，与现有 Pick 工作进程保持相同边界：

1. 等待 `/arm/tasks/drop_object`；
2. 发送经过配置和范围校验的桶底中心；
3. 输出 `CHECK_PRECONDITIONS -> PLAN_RELEASE -> MOVE_RELEASE -> RELEASE -> STOWED`；
4. 只有 Action `SUCCEEDED` 且最终状态为 `READY_STOWED/PAYLOAD_EMPTY` 才返回成功；
5. 超时不擅自取消已在真机执行的动作，主网关保持 Go2 趴下并锁停。

投放前还必须重新读取 `/arm/task_status`，确认物体仍被持有。投放成功后必须重新读取
状态并等待 D1 回到 STOWED，之后才允许 Go2 站立。

## 7. 连续巡检与重复目标抑制

每轮成功投放后：

1. 将已投放目标的世界坐标加入短期忽略集合；
2. 将投放区周围配置半径内的检测全部忽略，避免把桶里的垃圾重新抓取；
3. 重置视觉导航控制器和 UDP sequence/reset epoch；
4. 回到巡检恢复位后开始下一轮搜索；
5. 连续完成指定次数的完整扫描仍无目标时停车，或按配置继续循环。

MVP 使用类别与空间门控，不做人脸/实例重识别。若同一区域有多个相邻同类物体，
忽略半径必须小于物体间距，否则应升级为地图级实例跟踪。

## 8. 失败恢复原则

- 抓取失败：Go2 保持趴下；D1 若已回 STOWED/EMPTY，可由操作员决定是否重新摆位。
- 抓取成功但站立失败：保持夹持和零速度，不自动投放。
- 运输失败：Go2 停稳，D1 保持 CARRY；禁止停止 D1 栈或断电。
- 投放规划失败：Go2 保持趴下且 D1 保持持物；修改投放准备位后再由操作员确认。
- 已开爪但回 STOWED 失败：按 D1 Action 的实际 payload 状态处理，不能靠肉眼猜状态。
- 任一进程退出：唯一 Sport 网关连续发送停止，任务不会自动进入下一轮。

## 9. 地图导航版本的后续增强

地图闭环跑通后继续增强：

- 在投放区最后 0.5 m 使用颜色标志、AprilTag 或容器几何做视觉精停；
- 只有精停成功才向 D1 发送 DropObject。

固定世界坐标适合已建图且定位可靠的场地；纯视觉标志适合移动过的垃圾桶。最终方案
可以采用“地图导航到附近 + 视觉标志精停”，但不是最小闭环的前置条件。

## 10. 实施前必须确定的参数

以下参数不能由软件从当前仓库安全推断：

1. 新地图中的投放准备位、最终朝向和固定巡检边界；
2. 篮子位于 D1 右侧时，底部中心在站立姿态 `base_link` 中的实测坐标；
3. 站立释放姿态 plan-only 是否可达；不可达时才回退到趴下投放；
4. 投放后返回固定巡检起点，还是沿一组巡检路点继续；
5. 一直循环、固定件数停止，还是多圈无目标后停止。

## 11. `trash_room_v1` 现场记录

2026-09-14 已完成房间建图并保存为独立场景：

```text
/home/liuzeqi/EAI/go2/config/trash_room_v1.posegraph
/home/liuzeqi/EAI/go2/config/trash_room_v1.data
/home/liuzeqi/EAI/go2/maps/trash_room_v1.pgm
/home/liuzeqi/EAI/go2/maps/trash_room_v1.yaml
```

建图结束时 Go2 站稳、黄色篮子位于机身/机械臂右侧；捕获的候选投放停车位为：

```text
map: x=-1.878 m, y=0.163 m, yaw=10.55 deg
```

重新加载 pose graph 并发布保存时的初始位姿后，定位结果与建图结束值只相差约
`8 mm / 0.2 deg`，该候选停车位已通过静态定位回放。

操作者指定该停车位前方的开阔区域为垃圾拾取巡检区。具体巡检四点仍需在地图上
点击确认，不能仅根据“前方”自动生成。2026-09-15 已通过 RViz 保存四点凸围栏，
面积为 `6.39 m^2`：

```text
(0.276,  1.319)
(0.545, -2.516)
(-1.142, -2.611)
(-1.401,  1.104)
```

围栏文件为 `/home/liuzeqi/EAI/go2/config/trash_room_v1_boundary.json`。当前纯定位
RViz 配置未订阅 `/detected_frontiers` MarkerArray，因此点击时界面不显示标记，
但 `/clicked_point` 与采集节点通信正常；可在 RViz 中手动添加该 MarkerArray 显示。
完整现场参数存放在
`integration/config/real_mission.local.yaml`。

建图阶段改用纯 `go2_slamtoolbox.launch.py`，不启动 Nav2、速度桥或 frontier
explorer。原先把完整 `explore.launch.py` 用于新地图时会加载旧的固定围栏，导致
Nav2 持续报告机器人位于旧裁剪地图之外；该提示不属于雷达故障。

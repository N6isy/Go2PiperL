# 三类循环板端部署记录

日期：2026-10-08。下文按时间追加：初次部署只启动 D1，后来进行了获授权的现场试运行，随后转为无运动诊断。不能将最初的检查状态当作当前三轮验收结果。

## 部署内容

板端目录：`/home/lzq/Project/Go2_Codebase`，地址：`lzq@192.168.123.18`。

同步了以下 7 个文件，没有整仓覆盖，也没有修改地图、标定、网络或模型：

- `manipulation/src/d1_interfaces/action/PickObject.action`
- `manipulation/src/d1_manipulation/srv/DetectTarget.srv`
- `manipulation/src/d1_manipulation/src/pick_object_server.cpp`
- `manipulation/src/d1_manipulation/scripts/detect_target_server.py`
- `manipulation/src/d1_manipulation/src/drop_object_server.cpp`
- `manipulation/src/d1_manipulation/config/observe_target.yaml`
- `manipulation/src/d1_manipulation/test/test_gripper_profiles.py`

前四项贯通 `expected_class`，防止选中 A 却抓取 B。后三项补齐本地已有、但旧板端未部署的固定正前伸实现，使真实持物和空载演示使用同一固定前伸分支。目标仍是 `[0.70, 0.01, -0.225] m`，没有重新修改已确认的投放位置。

被替换的原文件保存在板端 `.codex_deploy_backups/three_object_20261008/originals/`，可逐项恢复；不要直接整目录回滚正在运行的控制栈。

## 构建与测试

使用现有 `unitree-d1-manipulation:arm64` 镜像，无网络、无设备映射的临时容器编译。构建使用系统 `/usr/bin/python3`，避开镜像默认 Conda Python 缺少 ROS 构建依赖的问题；使用原有 root 构建方式兼容旧 install 文件权限。

`d1_interfaces`、`d1_manipulation` 编译通过。板端 7 个 CTest 组全部通过：观察几何、轨迹平滑、任务状态机、感知适配、夹爪配置、失败诊断、安全区域标定。测试 ROS 域为 99，不向真机发动作。

开发机 `integration/build_gateway_interfaces.sh` 重新构建通过。启动脚本的接口检查改用完整读取输出的 `grep`，避免 `grep -q` 提前关闭管道产生 BrokenPipe 而误报接口失败。

板端构建日志：`manipulation/build/three_class_deploy_logs/`。

## 实际启动检查

只启动 D1，前相机网络推流保持停止。D1 启动期间自动完成了关节 STOWED 初始化；没有发送抓取、投放或 Go2 行走指令。

实际读取结果：

```text
state: 1
payload_state: 0
canonical_pose: 0
failure_code: ''
front_fixed_enabled: True
front_fixed_target_base_link_m: [0.70, 0.01, -0.225]
```

PickObject Action 和 DetectTarget 服务均读取到 `string expected_class`；管理器验证 `/d1/joint_states` 可用。D1 日志：`/tmp/go2_d1_integrated_services/d1.log`。

启动日志仍有 RealSense 参数、KDL 根惯量和 Go2 其他 TF 树对象的警告；这些不代表三类任务已验收。当前 D1 初始化及基础规划场景通过，但整任务仍须下一轮现场受监护验证。

## 下一步边界

三类实际拾取—返篮—投放循环尚未执行，不能称为真机三轮成功。下一次须重新确认固定开机点、定位、三件目标和现场看护，再按 [当前操作手册](THREE_OBJECT_OPERATOR_GUIDE_CN.md) 启动三类任务。

## 当晚现场验收：未通过

操作者随后授权三轮验收。启动时发现旧定位实例位姿与固定起点不符，任务在巡检运动前被中止；停止旧定位后，固定起点重新匹配为约 `(-1.95, 0.17, 1.5°)`。

首次空载前往巡检入口的路径检查误用了持物条件，在发送导航目标前退出。已修正 `return_payload_to_drop_zone.py`：空载阶段必须 EMPTY/STOWED，实际持物阶段仍必须 HELD/CARRY；运行中回调及发目标前检查共用同一判据。新增 6 项状态组合测试，连同三类调度和类别约束共 19 项通过。

修正后 Go2 实际导航到巡检入口，发现并锁定黄色立方体，成功完成固定前进约 `0.201 m`。随后左转过程中，雷达转向扫掠距离变成 `0.020 m`，触发 `lidar_obstacle_entered_turn_sweep` 停车。尚未趴下、抓取或投放，完成数为 0/3。运动进程、推流和本轮定位均已退出，D1 保留运行。

本轮日志：`integration/output/three_object_mission/20261008_205016_543392/`；拾取日志：`integration/output/integrated_supervisor/20261008_205129/`。

退出时另出现 ROS context 已关闭的 RCLError，它发生在停车后，不是此次停车原因。仍须核对雷达近点来源、现场转向空间及退出异常；不能将这次试运行记为三轮通过，也不能绕过雷达近点直接重跑。

## 雷达近点后续诊断

现场确认停稳、无碰撞且左侧转向范围无物体后，只读采集 100 帧静止点云：左转最小余量约 `1.003 m`，右转约 `0.929 m`，没有低于 6 cm 的帧。未保存上轮触发瞬间的点云，故不能确定它是真实近点、瞬时回波或运动时数据配对问题。

已加入 `lidar_fault_record.py`：拾取网关先锁定 STOP，再保存触发点云（odom/body）、点云时戳、接收时与判断时的机身姿态、数据年龄、剩余转角及门槛所用机身尺寸。保存失败不会解除 STOP。没有调低或禁用雷达门槛。

用户批准后运行一次 `validate_go2_turn_only.py --execute --confirm GO2_ATTENDED_TURN_ONLY --yaw-rate 0.20 --lidar-audit`。最多 1 秒，不平移、不动 D1；临时关闭独立避障，仍保留 12 cm 启动检查和 6 cm 紧急雷达检查。结果：转角 `+8.1°`、平移变化 `0.016 m`、19 条 MOVE 回应均 code 0，最小雷达余量 `0.979 m`。StopMove 已发送，独立避障恢复读回为 true。

记录：`integration/output/lidar_faults/20261008_210244_319608.json` 及同名 `.npz`。相关测试 21 项通过。这是短时转向通过，不是三类循环通过；后续完整测试若复现停车，应先分析自动保存的触发记录。

## 回固定起点后的再次验收：定位数据中断

用户返回固定起点后再次授权，任务日志为 `integration/output/three_object_mission/20261008_210433_261043/`。自动定位通过，约 `(-1.92, 0.13, 4.7°)`；D1 空载 STOWED，导航接受约 0.80 m 的巡检入口路径。但行走启动后客户端触发 `localization_stale`，尚未发现目标、未抓取或投放，完成 0/3。

定位日志有点云转换 Message Filter 队列满及时间缓存不匹配提示。退出时独立避障恢复查询未找到服务；随后单独补发 StopMove 并恢复，读回 `INDEPENDENT_AVOIDANCE_RESTORED=true`。整任务已退出，D1 保留。

在不启动 Nav2/RViz、不发运动指令的单独定位检查中，30 秒内扫描与 TF 持续更新，未复现中断；不能据此确认根因或称整栈稳定。已给导航客户端增加精确诊断：TF 错误/年龄、扫描发布者数及接收年龄，保持原新鲜度阈值不变。相关 ROS 新鲜度、记录和空载状态测试 16 项通过。诊断日志：`/tmp/go2_localization_health_probe.log` 与 `.json`；检查结束已关闭这套临时定位。

继续运动前需重新确认现场及实际定位；不因无运动检查通过而自动重试三类任务。

## 整栈静止诊断：尚未确认通信根因

此后测试只启动定位和 Nav2，不发送导航目标；新增 `enable_motion_bridge:=false` 禁用 Nav2 到 Sport 的运动桥，监听中未发现 MOVE。测试结束关闭临时定位和导航，不操作 D1。

开发机外部导航工作区的 `go2_driver_py/driver.py` 将 Sport/LowState 订阅改为 BEST_EFFORT、depth=1，避免实时状态积压；只重新编译该包，没有改变坐标计算或运动参数。原文件备份为 `/tmp/go2_driver_before_sensor_qos_20261008.py`。这是待整栈验证的通信改动，不代表已找到根因。

60 秒整栈测试结果并不一致：

- 开 RViz 时，一次出现 odom→base 启动延迟约 16 秒；另一次 odom→base 正常，但开发机原始点云约 54 秒没有更新。板端随后仍可读到点云。
- 不开 RViz 时，启动约 20 秒后点云、扫描、TF 均持续更新至 60 秒测试结束；扫描约 4 Hz，最终原始点云接收年龄约 0 秒、扫描年龄约 0.087 秒。

上述现象提示需继续隔离 DDS 发现/无线传输及显示订阅影响，**不能据此断言 RViz 是根因，也不能认为修改 QoS 已修复整流程**。没有放宽扫描/TF 新鲜度门槛。不开 RViz 的原始记录已保存到 `integration/output/localization_diagnostics/20261008_stationary_no_rviz/`，避免临时日志被下一次检查覆盖。

操作者可让 Go2 趴稳休息；趴下改变机身高度，此时只检查通信连续性，不校准站姿地图位置，也不验收导航。恢复运动前需站稳并重新核对定位和现场安全。三类循环仍完成 0/3。

## 后续对照测试受网络不可达阻断

再次进行 105 秒静止对照：同一定位/Nav2 实例前 35 秒不开 RViz，中间 35 秒开 RViz，最后关闭 RViz。全程未收到 Sport 状态或原始点云；打开 RViz 之前就已无数据，所以本次不能用于判定 RViz 的影响。临时定位、Nav2、RViz 均已关闭，运动桥全程禁用，没有发导航目标或 MOVE，也未操作 D1。

开发机 Wi-Fi 为 `Xiaomi_2E15`、IP 为 `192.168.123.110/24`，到 `192.168.123.18` 的路由仍指向 `wlp4s0`，但该地址邻居解析为 `FAILED`，SSH 先超时后报告 `No route to host`。网卡统计没有接收错误或丢包；这不能证明无线正常，但当前直接阻断条件是旧板端地址不可达，而不是导航规划失败。需现场确认板端供电、上行网线和路由器中的板端 IP，恢复连接后再继续对照；不要通过放宽定位门槛绕过无数据状态。

记录：`integration/output/localization_diagnostics/20261008_phased_rviz_network_unreachable/`。本次没有修改网络或运动参数。

## 网线重新接好后的静止对照

操作者指出上行网线松动，重新接好后 SSH 恢复，D1 容器仍在运行。随后进行了两次 105 秒对照，均不发送目标、禁用运动桥，不操作 D1。

第一次使用原 DDS 配置，在第 35 秒打开 RViz、第 70 秒关闭；打开前、中间及关闭后均出现数秒原始点云中断，三个阶段观测到的最大接收年龄分别约 6.59、5.76、4.85 秒。状态与 odom→base 在后半段仍持续更新，地图 TF 则随扫描变旧。

第二次仅给诊断进程使用 `AllowMulticast=spdp`（发现保留组播，数据使用单播；参见 [Cyclone DDS 官方说明](https://cyclonedds.io/docs/cyclonedds/0.10.2/config/cyclonedds_specifics.html)），没有永久改系统配置。三个阶段仍出现最长约 6.56、7.56、7.36 秒的接收年龄，因此此次单播试验没有解决问题。

板端容器同步只读订阅 40 秒：收到 131 帧，最大相邻到达间隔 6.95 秒，另有 5.62、3.10、5.52 秒间隔。该观测表明问题不只出现在开发机 Wi-Fi/RViz；但订阅接收间断仍不能直接证明雷达硬件停止发布，需要区分发布源与 Go2 到扩展板之间的数据链路。

开发机读取一条 `/utlidar/lidar_state`：`error_state=0`，`cloud_frequency≈10.41`，`cloud_packet_loss_rate≈4.42`，`imu_packet_loss_rate=0`。记录原字段数值，不将丢包字段未经核实地解释成百分比，也不据单条状态认定设备完全正常。板端容器缺少该状态消息类型，因此改由开发机已有 Unitree 消息包读取。

记录分别保存于 `integration/output/localization_diagnostics/20261008_phased_rviz_reconnected/`、`20261008_phased_rviz_unicast/`。下一步比较同一时段 RELIABLE 与 BEST_EFFORT 订阅，不放宽新鲜度门槛，不自动恢复三类真机验收。

停止临时定位/Nav2 后，使用独立只读进程同时比较两种订阅 35 秒：两者均收到 322 帧，最大到达间隔约 0.342 秒，没有超过 1 秒的间隔。同期雷达状态错误码持续为 0，频率及丢包指标波动。该结果不能证明可靠订阅更好（两者本轮表现一致），也不能将前面的中断归因于雷达硬件；目前需进一步检查整栈启动/多订阅负荷下的 DDS 数据链路。没有据此永久更改点云 QoS 或发布虚假新鲜帧。

## 本地旧点云混入修复及剩余阻断

尝试将定位原始点云订阅改为 RELIABLE、depth=1 后，105 秒整栈测试仍有数秒中断，故该候选修改已撤回，保留原 sensor-data QoS。Nav2 当前只使用 `/scan`，没有额外订阅 voxel-map 作为代价地图观测源；未修改规划器、速度、路径或运动门槛。

已修正 `fresh_lidar_cloud.py` 的两个确定问题：

- 原始帧中断超过现有 `MAX_SOURCE_AGE_S=0.35` 秒后，新帧到达先清空之前的积累窗口，避免旧点再次混入新扫描。
- 源时戳重复或倒序的帧不再更新接收时间，也不进入积累窗口，避免重传旧帧被当成新数据。

新鲜度门槛和扫描发布频率未放宽。新增 3 项旧帧/间断测试，连同现有点云、新鲜度、机械臂状态测试共 21 项通过，测试未初始化真机 DDS。

修复后 60 秒无运动整栈验证中，仍记录去畸变点云到达间断 `10.969、5.935、5.359、5.765` 秒；对应源时戳跳跃约 `11.204、5.933、5.352、5.766` 秒。它们不是导航客户端单纯等待或一批完整旧帧晚到的现象，但仍需区分上游漏收与发布源停发。同期雷达状态 272 帧，错误码均为 0，报告点云频率范围约 `1.38..11.15`，丢包字段范围约 `2.21..22.65`。因此不能把错误码为 0 解读为点云稳定。

记录：`integration/output/localization_diagnostics/20261008_reliable_reader_candidate/`、`20261008_raw_and_deskewed/`、`20261008_gap_history_fix/`。旧帧混入问题已修复，但上游数据中断尚未解决，三类循环仍不能宣布通过。所有测试运动桥禁用、没有目标/MOVE，D1 未重启或执行动作。

## UDP 缓冲实测与待部署候选

在整栈静止运行前后读取板端内核 UDP 计数：`RcvbufErrors` 从 2092073 增至 2293671（增加 201598），`SndbufErrors` 从 6130899 增至 6617723（增加 486824）。这是本段观测窗口正在发生的错误，不是仅引用历史累计计数。`rmem_max/wmem_max` 均为 212992 字节。板端 `/proc/net/udp` 的丢包集中在 7430、7432、7436 等 DDS 发现端口。该证据证明通信缓冲异常，但不足以保证扩大缓冲就能单独根治雷达间断。

本地新增 `manipulation/deploy/fastdds_robot.xml`：保留默认 UDP/SHM，明确请求接收 4194304、发送 1048576 字节。配置方式依据 [Fast DDS 2.6 官方缓冲调优说明](https://fast-dds.docs.eprosima.com/en/v2.6.11/fastdds/use_cases/large_data/large_data.html)。通过本机 Humble Fast DDS 的 `load_profiles()` 读取默认 Participant QoS，实际得到这两个数值；测试没有创建 Participant、ROS 节点或命令发布者。

新增 `manage_dds_buffers.sh`，显式确认后仅提高内核最大申请值至至少 16 MiB，不改默认缓冲、不写持久化系统配置。D1 启动器加载该 XML，并在内核上限不足时给出提示。已有套接字需要重建，故效果验证须先得到 D1 重启授权。**这三个文件目前未部署，未执行调参或重启。**

三类入口的定位准备改为单个持续检查进程，要求连续新鲜 3 秒且位于记录脚印附近，拒绝多套定位和离开固定起点的旧定位。每轮新增发现耗时记录。本次点云、状态、调度、类别约束、定位门槛和 DDS 解析的 38 项针对性测试通过；Shell 语法及 Python 编译检查通过。

待完成：现场空夹爪/托稳/路径清空确认 → 同步通信补丁 → 调参并重启 D1 → 禁运动桥整栈静止验证 → 获新运动授权后验收三类。当前完成数仍为 0/3；保留姿态稳定等待、运动限速与定位新鲜度保护，不以删除保护换取“跑通”。

## 2026-10-09：实际部署、启动与静止复测

三个通信文件已同步板端，原启动器备份位于 `.codex_deploy_backups/dds_buffers_20261008/`。10 月 8 日第一次重启被腕部相机缺失阻止，未绕过预检。10 月 9 日板端重启后，两路相机重新识别，序列号为 243222071711、233622079350；临时内核缓冲参数重启后回到 212992，因此在收到当日现场授权后重新调至 16777216。

D1 管理进程 pid=3955，容器已加载 `FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/deploy/fastdds_robot.xml`。启动初始化完成，读到 READY_STOWED / EMPTY / STOWED，没有发抓取、投放或 Go2 行走目标。操作者随后让 Go2 趴稳。

关闭运动桥的定位/Nav2 60 秒检查：收到去畸变点云 256 帧、扫描 103 帧、Sport 状态 1191 帧。最大相邻点云间隔 5.864 秒、扫描间隔 5.975 秒，Sport 状态最大间隔约 0.269 秒。无 MOVE 观测、未发送导航目标。临时定位和 Nav2 已退出，D1 保持运行，前相机推流保持停止。

板端 UDP 计数在 D1 启动后读取接收/发送缓冲错误为 0/0；整栈检查后为 0/1301。接收错误未增加，发送错误仍有少量增加，不能称为全部网络错误消除。板端独立订阅 30 秒另收到 147 帧，出现到达间隔 5.642、5.731 秒，对应源时戳跳跃 5.642、5.732 秒。其采集与开发机整栈窗口只部分重合，不能作为全程严格同步对照，但确认板端也存在接收间断，不只是开发机 Wi-Fi 或 RViz 画面。

证据目录：`integration/output/localization_diagnostics/20261009_dds_buffers_static/`。下一步应继续隔离上游雷达发布/内部链路及 D1 并行负载；目前未确定雷达硬件故障，也未证明缓冲调整单独解决了定位。三类真机完成数仍为 0/3。

## 2026-10-09 后续隔离：雷达服务恢复仍未通过

用户允许停止 D1，对照后仍有 5.660 秒点云间断；IMU 和 Sport 状态连续。用户现场确认雷达持续旋转、没有接触。雷达 OFF→ON 后仍间断 5.464 秒。通过 DDS 发现确认点云源为内部板 192.168.123.161 的 `unitree_lidar_dds_node`，不是扩展板项目代码。数据序号在一次 5.532 秒间断前后为 1360→1361，支持源端/上游暂停产生或发送阻塞，而非开发机漏掉一批帧；内部板 SSH 拒绝连接，未读取到驱动日志。

按用户允许，仅通过官方 RobotState API 重启 `unitree_lidar`，关闭/开启应答及最终列表均确认成功。35 秒复测仍有 5.597、5.772 秒点云间断，此恢复无效，不再盲目重复。未修改运动控制/固件、未发送行走或机械臂动作、未放宽新鲜度保护。

当前 D1、前相机推流、定位和 Nav2 停止，Go2 趴稳，雷达服务已恢复开启。详见 [可供宇树技术支持使用的故障记录](LIDAR_SOURCE_FAULT_20261009_CN.md)。需要内部雷达采集/驱动日志进一步区分固件、串口链路、供电或硬件；不能凭现有观测判定某个硬件已损坏。三类验收仍未开始。

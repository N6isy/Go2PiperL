# 原D1黄方块抓取逻辑到PiPER-L的适配（2026-11-02）

## 目标与当前边界

沿用原D1的`COARSE/FINE → 候选筛选 → MOVE_PREGRASP → FINETUNE_GRASP → confirmDescent → GRASP → attach → LIFT`。桌面验证额外包含原位放回与退离；不接Go2、不继承D1关节角、相机外参或夹爪角度换算。

当前真实黄色方块抓取、抬升、原位放回仍未完成。三轮近距离对齐和首个10mm下降是10月30日已有验收；本次不能把离线模型通过或新的执行代码测试通过当作新的真机抓取成功。

## 模块对照与复用

| 原D1环节 | PiPER-L对应位置 | 当前状态 |
|---|---|---|
| detect_target_server的平面、方块顶面拟合 | `tabletop.py`、原`d1_perception_adapter` | 继续复用原模型和几何助手 |
| YellowCubePickStrategy四向候选及关节代价排序 | `strategies.py`、`tools/plan_tabletop.py::ranked_candidates` | IK筛选、J5加权关节运动代价、完整路径检查；不再取首个未排序方向 |
| stop-and-look FINETUNE | `tabletop_finetune.py`、`tools/run_cube_finetune.py` | 11月2日自动完成三次修正，视觉估计误差35.77mm降至0.141mm；仍非物理精度认证 |
| 从实际预抓取点confirmDescent | `full_grasp_offline.py`、`tools/plan_full_grasp_offline.py` | 新同步观测及当前关节输入，取消历史五指令下降日志依赖 |
| commandGripper/verifyHeldObject | `cube_gripper.py`、`run_empty_gripper_test.py --prepare-current-pose` | 本次实测当前开度94.6mm使能保持成功；宽度与力联合接触判断仅离线测试，尚未真机夹持 |
| makeAttachedObject | `cube_contact.py`、`tools/check_full_grasp_moveit.py` | 带余量有向盒，使用夹持时的TCP到物体变换随动 |
| PickObject状态顺序 | `d1_cube_task.py` | 注入式状态机测试通过；完整真实runtime尚未连接和验收 |
| 轨迹执行与取消 | 原bench入口、`trajectory_stream.py`、`bench_failure.py` | 单轴整段恢复已实测；多轴大目标合并失败并封锁；时间插值短测及连续粗接近、三次近距修正均已实测通过 |

## 动态规划输入

完整规划入口现在读取`--observation`目录中的`sample.json`、`metadata.json`和`analysis/report.json`。关节角来自该组同步CAN数据；目标来自同一观测，带时间戳、静止窗口、手眼与模型一致性检查。默认拒绝超过5分钟的记录，`--allow-recorded`仅用于明确的离线回归，不生成硬件执行权限。

```bash
/usr/bin/python3 tools/plan_full_grasp_offline.py \
  --observation output/新的已对齐同步观测目录 \
  --output output/新的完整抓取提案.json
```

不再要求方块等于上次坐标，或恰好有124条指令。夹爪开度由测量盒体在闭合方向上的投影加余量得到；闭合目标是测量宽度减受限压缩量，不能将指令返回当成夹持证据。插入量按物体高度比例和最小桌面间隙生成，抬升距离是相对夹持点的策略参数。输出保存参数、来源哈希、实际指令数，始终是离线提案。

粗接近另沿用`run_tabletop_assessment.py`。新任务从观察位运行它；近距离对齐后再从新的观测生成最终下降和携物路径，不缓存旧下降起点。

## 接触与携物模型

世界中的方块和夹持中的方块都使用测得尺寸、朝向的盒体，盒体每面默认增加2mm余量；桌面增加2mm余量。没有使用原来的大圆柱和携物包围球，也没有关闭全局碰撞矩阵。

MoveIt返回接触时，额外按阶段、对象名称、接触点和穿透深度判断是否是预期接触：

- 接近和插入：两指张开，指与方块接触仍视为碰撞。
- 闭爪、携物、释放：只允许两根夹指与当前目标之间、指端限定区域及内侧夹面附近的有限接触。机械臂、相机、支架与任何环境的碰撞不豁免。
- 物体与桌面：仅接受由支撑关系和有限模型余量解释的接触，物体真实盒体不能穿入桌面超过1mm。
- 携物期间，接触点、盒体顶面和物体姿态都随TCP运动；不能继续拿原桌面顶面位置判定手指接触。

历史数据回放：`output/d1_cube_migration_20261102_replay.json`生成117条指令；`output/d1_cube_contacts_20261102_replay_b.json`九阶段共302个模型状态均通过。硬件许可仍为false，现场夹持、实际接触、物体随动和TCP精度并未因此获得认证。

## 本次执行问题与处理

1. 冷启动首个边界目标再次出现控制器J2/J3/J5约`-0.720/+0.475/+0.496°`跳变，同期电机位置不变。按已记录模式在支撑下单次复位同步后恢复。内部原因仍未确认。
2. 单轴连续恢复已替代逐度走停：原33个小目标改为5个整段目标，并重新细采样检查。J5在1%速度下整段收回，最后保持10秒，成功退出后保留使能。
3. 多轴PTP合并粗接近在第二段失败。J5推进快于其他轴，电机估计偏离规划线约0.525°，超过0.5°保护。**该合并执行方式已在实机入口封锁，不能复用`ready_b/hover_manifest.json`再次执行。**
4. 此次故障处理发送阻尼停止，用户确认明显下垂。随后在支撑下复位恢复保持力，最后只执行单轴连续收回，成功保持于约`[90.065,0,0,0,0,0]°`。
5. `TrackingDeviation`现有专用的实测位置停止验证分支，参考本机官方`AgxArmRosNode._emergency_stop_callback`在现代固件上的`move_j(current_q)`做法；仅处理已识别的路径跟踪错误。通信丢失、硬件错误、过速、保持验证失败不冒充安全保位。该新分支尚未真机故障验收，不能承诺所有错误都不会下垂。

## 后续执行适配

原D1执行的是轨迹，不是一串等待到位的小目标，也不是多轴大目标一次发送。`trajectory_stream.py`为此保留原规划折线，以20Hz、最大1°/s的参考速度插值发送小位置目标；反馈落后超过0.25°时暂停推进参考，持续检查路径、CAN/电机相对变化和进度，最终才做端点保持。

该后端已通过模拟及受限真机短测；普通执行仍要求有效的短测记录和当前路径碰撞证据。专用短测只允许从左侧收拢位出发，J2最多+2°、J3最多-2°、J5最多+1°并返回原位，禁止夹爪操作和完整接近。短测必须有独立碰撞报告及专门现场授权；不能用它解锁全路径或全局硬件开关。

自动近距入口：

```bash
/usr/bin/python3 tools/run_cube_finetune.py \
  --output output/新的近距循环记录目录 \
  --camera-profile output/本次粗规划目录/analysis/plan_with_mount.camera.json \
  --vision-python /home/liuzeqi/miniconda3/envs/isaaclab/bin/python \
  --sdk-python /home/liuzeqi/.venvs/piper-l-readonly/bin/python \
  --sdk-site /home/liuzeqi/.venvs/piper-l-readonly/lib/python3.10/site-packages
```

默认只评估一次。明确授权后追加`--execute --confirm SUPERVISED_PIPER_L_TABLETOP_NO_CONTACT`才运行有界近距循环，最多6次、累计60mm，发现发散或不收敛即停；此入口不下降、不闭爪。追加本次有效的`--stream-record`时，使用已验证的时间插值后端；记录绑定软件、标定、启动会话及测试时间，不授权完整抓取。

本次已完成时间插值短路径、连续粗接近和自动近距循环。下一实机里程碑是经现场核对后的最终接近和受限夹持；完整任务的真实执行适配尚未连接完成。最终闭爪前仍需验证受限接触反馈，抬升后必须确认物体随动、无滑脱，放回支撑确认前禁止自动释放。位置泛化需在多个安全可达位置重复统计，不能从单次几何回归推出抓取成功率。

## 11月2日最新实机记录

- 短测：`output/stream_short_20261102_172648_443630/`，实际峰值J2约+2°、J3约−1.987°、J5约+1.011°，返回原位并保持，未操作夹爪。
- 连续粗接近：`output/d1_cube_no_contact_20261102_173517_404593/coarse/execute.jsonl`，2316个小插值目标，终点保持成功。
- 自动近距修正：同目录`finetune_resume/`，三次修正后`FINETUNE_ALIGNED`；视觉估计横向误差0.1409mm，模型估计TCP距顶面约93.01mm。未下降、未闭爪，退出保留六轴使能。
- 第一轮修正发送前发现12mm向量浮点长度为12.000000000000002mm，被边界比较误拒绝。修正仅增加1e-9m数值比较容差，物理修正上限仍12mm；未因此发送停止或复位。
- 新观测生成`finetune_resume/full_grasp_proposal.json`：9阶段118条机械臂候选指令；`full_grasp_collision.json`共306个状态通过分阶段接触/碰撞检查。仍标记`BLOCKED_FOR_HARDWARE`，不代表真实夹持与抬升通过。
- 单元测试：421通过、2跳过；1条现有xacro弃用提示。

当前位置需重新读取反馈后才能继续。保持使能不代表允许无看护运行；当前轨迹不能替代下一次目标移动后的重新观测与重新规划。

## 真实夹取前的物理高度差异（本轮未下降、未闭爪）

用户目视确认横向对齐，尺量最低指尖到桌面约160mm、方块约50mm、两指内侧约93mm。只读CAN复核关节仍为约`[91.881,116.673,-102.246,0.993,78.908,5.494]°`，六轴与夹爪均使能、无错误，反馈开度94.6mm。

`tools/check_tabletop_tip_height.py`按原厂STL全部顶点、两根夹指的实际变换和同组观测桌面平面，计算垂直高度分别为141.82mm、144.11mm；最低点与尺量值相差18.18mm。结果保存于`output/grasp_tip_height_audit_20261102.json`，状态为`HEIGHT_DISCREPANCY_BLOCKS_CONTACT`。该诊断不修订TCP/手眼，不自动添加高度补偿，也不授予运动权限。

已确认URDF固定法兰与夹爪连接、名义TCP引用之间未漏算固定连接；但无法仅凭一个高度确定实际工具长度、手眼外参、桌面估计各自的误差。需要进一步核对法兰面到指尖长度及法兰中心到桌面高度。原完整候选仍只能用于诊断，不能直接下发真实夹取。

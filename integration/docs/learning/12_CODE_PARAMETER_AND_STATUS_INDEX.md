# 12 · 代码、参数、术语与验证状态索引

[返回目录](README.md) · 上一章：[测试练习](11_TESTING_AND_LEARNING_LABS.md)

## 1. 按“我想知道什么”找代码

以下链接相对本教程目录，适合本地Markdown阅读器直接跳转。

| 问题 | 首先读 | 接着读 |
| --- | --- | --- |
| 三轮怎么循环、怎么记完成？ | [three_object_mission.py](../../three_object_mission.py) | [run_three_object_mission.sh](../../run_three_object_mission.sh) |
| 一轮怎么启动清理进程？ | [run_integrated_real_task.sh](../../run_integrated_real_task.sh) | [manage_go2_board_services.sh](../../manage_go2_board_services.sh) |
| 哪个目标先被选中？ | [pickup_watch_policy.py](../../pickup_watch_policy.py) | [pickup_entry_handoff.py](../../pickup_entry_handoff.py) |
| 前相机怎么传数据？ | [network_rgbd_source.py](../../network_rgbd_source.py) | [Orin发送器](../../orin/go2_orin_rgbd_streamer.cpp) |
| 识别和深度怎么结合？ | [PerceptionRuntime](../../../vision/perception_runtime/runtime.py) | [DepthFilter](../../../vision/perception_runtime/depth_filter.py) |
| 视觉怎么产生速度？ | [视觉控制器](../../../navigation/go2_navigation/controller.py) | [trash_collection_pipeline.py](../../trash_collection_pipeline.py) |
| Go2真正收到什么？ | [go2_sport_task_gateway.py](../../go2_sport_task_gateway.py) | [run_go2_task_gateway.sh](../../run_go2_task_gateway.sh) |
| 横移为何微调/停车？ | [segmented_lateral_policy.py](../../segmented_lateral_policy.py) | [lateral_completion_policy.py](../../lateral_completion_policy.py) |
| 直行如何纠偏？ | [forward_heading_control.py](../../forward_heading_control.py) | [对应测试](../../tests/test_forward_heading_control.py) |
| 转身碰撞余量怎么计算？ | [lidar_turn_clearance.py](../../lidar_turn_clearance.py) | [turn_completion_policy.py](../../turn_completion_policy.py) |
| 固定点定位如何启动？ | [front_basket_localization.launch.py](../../front_basket_localization.launch.py) | [initial_pose_gate.py](../../initial_pose_gate.py) |
| 雷达数据如何接定位？ | [fresh_lidar_cloud.py](../../fresh_lidar_cloud.py) | [返篮客户端诊断](../../return_payload_to_drop_zone.py) |
| 地图返篮如何到点？ | [return_payload_to_drop_zone.py](../../return_payload_to_drop_zone.py) | [run_commissioning_return_only.sh](../../run_commissioning_return_only.sh) |
| Nav2与视觉何时交接？ | [basket_visual_handoff.py](../../basket_visual_handoff.py) | [basket_reacquisition.py](../../basket_reacquisition.py) |
| 篮子识别为什么拒绝黄色碎片？ | [basket_rgbd_detector.py](../../basket_rgbd_detector.py) | [basket_alignment_policy.py](../../basket_alignment_policy.py) |
| 过近如何退让？ | [basket_reverse_recovery.py](../../basket_reverse_recovery.py) | [docking_feedback_guard.py](../../docking_feedback_guard.py) |
| 新固定腕动作在哪？ | [d1_fixed_wrist_demo.py](../../d1_fixed_wrist_demo.py) | [run_fixed_wrist_demo.sh](../../run_fixed_wrist_demo.sh) |
| 固定腕怎么准备？ | [run_fixed_wrist_prepare.sh](../../run_fixed_wrist_prepare.sh) | [原始反馈测试](../../tests/test_d1_raw_feedback_guard.py) |
| 机械臂真实关节执行器在哪？ | [d1_joint_segment_controller.cpp](../../../manipulation/src/d1_ros2_control/src/d1_joint_segment_controller.cpp) | [内部控制节点](../../../manipulation/third_party/unitree-d1-control/onboard/src/d1_control_node.cpp) |
| 网页怎么画图和计时？ | [task_dashboard.py](../../task_dashboard.py) | [dashboard_state.py](../../dashboard_state.py) |

## 2. 参数要看“默认 + 启动覆盖 + 最终执行”

同名参数可能在纯策略默认值、命令行默认值、shell设置和真实调用中各出现一次。只有最终进入执行器的值才是本次实际配置。

例如`BasketAlignmentConfig`源码默认深度不是当前三轮启动链采用的0.30 m；`NavigationConfig`模块默认速度也不是Go2当前实际限速。

| 当前任务项 | 基线数值/规则 | 配置入口 |
| --- | --- | --- |
| 三轮模式 | 固定腕、空载、不张爪 | 三轮命令的`--fixed-wrist-demo` |
| Nav2行进/转向上限 | 0.12 m/s、0.30 rad/s | `run_integrated_real_task.sh`与`run_commissioning_return_only.sh`顶部 |
| 视觉网关前向上限 | 0.10 m/s | `run_go2_task_gateway.sh`，再结合阶段逻辑 |
| 固定前行 | 0.20 m、0.08 m/s | 同上 |
| 拾取前转向 | 名义97°、容差7°、上限0.20 rad/s | 同上及`turn_completion_policy.py` |
| 固定腕转向选择 | 仅净空合格左转，目标留右侧 | 网关`_begin_post_center_task` |
| 横移 | 0.18 m、0.05 m/s；实际净进度确认 | 网关、横移策略 |
| 横移后短前行 | 0.10 m、0.05 m/s；有限航向纠偏 | 网关及`forward_heading_control.py` |
| 篮前地图到达XY容差 | 返篮专用0.10 m | 返篮启动链，非巡检全局统一值 |
| 篮前视觉目标 | 约0.28–0.30 m区间 | 停靠启动链及恢复策略 |
| 右侧朝下动作 | J0–4 `(25,18,6,9,66)°` | `ground-facing`显式profile |
| 右侧动作底座全路径包络 | ±30° | `check_compact_base_envelope` |
| 更远正前伸 | J0–4 `(0,50,-60,0,30)°` | `FIXED_WRIST_FRONT_REACH_PROFILE="farther"` |
| 腕轴和夹爪 | J5保持当次固定值；J6不执行开合 | 演示helper及真实执行控制器 |
| JPEG | 质量90、4:4:4，分辨率640×480，深度Z16 | 实际板端推流脚本及发送器 |

不建议把安全阈值当作“嫌慢就改”的参数。先确定瓶颈在推理、传输、进度、停稳、生命周期还是执行器。

## 3. 当前验证状态：给未来自己的交接清单

| 项目 | 截至2026-10-16的证据 | 还不能声称 |
| --- | --- | --- |
| 历史三轮 | 10-14有一次3/3空载流程记录 | 最新代码每次稳定3/3、三次真实抓取成功。 |
| 新右侧朝下姿态 | 实时往返规划、实机执行和独立折叠检查通过，用户确认合适 | 原底座受限已修复，或新三轮组合已验收。 |
| 新姿态接入 | 网关固定选择右侧ground-facing，左转不清空则停止；相关283测试通过 | 所有场地都能左转完成拾取。 |
| 最新横移策略 | 针对计时冲突/到位漏记有回归，相关测试通过 | 横移底层耦合、里程计误差已经根治。 |
| RGB-D JPEG | 包体减少，静止连续采样通过，传输/重连修复有测试 | 原故障确定是OOM，后续所有相机中止均消失。 |
| 雷达 | 有双端和静止负载对照，重启后基线恢复过 | 已确定某个硬件损坏或永不再断。 |
| D1原始反馈 | 独立序号检查能拒绝旧数据 | 串口、网络和内部执行板永不失联。 |
| USB3 | 同SSD同线材跨主机速率对照，排查收敛到载板/适配方向 | 已完成USB3修复；专项暂缓。 |
| 固定腕与canonical状态 | 独立折叠可通过，旧管理器仍可能拒绝 | 通用启动/停止/恢复门槛已全部统一适配。 |

## 4. 历史文档如何使用

| 文档 | 阅读用途 |
| --- | --- |
| [当前完整操作手册](../CURRENT_THREE_CYCLE_START_CN.md) | 当前上机步骤，最新日期补充优先。 |
| [10-16诊断](../DIAGNOSTIC_20261016_CN.md) | 最新底座受限、原始参数读取、新动作和横移修改证据。 |
| [10-15停止诊断](../DIAGNOSTIC_20261015_DEMO_STOP_CN.md) | 内部板失联、旧反馈与原始DDS修复。 |
| [10-14联调记录](../DIAGNOSTIC_20261014_CN.md) | 完整三轮、横移与局部停靠案例。 |
| [横移说明](../SEGMENTED_LATERAL_20261015_CN.md) | 不同横移方案的演进与验证边界。 |
| [无线/USB/机械臂记录](../HARDWARE_WIFI_USB_ARM_20261015_CN.md) | 硬件对照实验；不是购置或刷机操作指南。 |
| [雷达隔离记录](../LIDAR_SOURCE_FAULT_20261009_CN.md) | 旧间歇断流与重启后的不同实验状态。 |
| [代码审查](../CODE_REVIEW_20261013_CN.md) | 既有缺口和软件修复范围。 |
| [仓库复现指南](../../../docs/REPRODUCTION_GUIDE.md) | 更广部署背景；具体命令需与当前模式核对。 |

旧文档里“尚未实现”可能后来实现，“已经通过”也可能对应不同参数版本。以时间、代码版本和实验目录关联，不要只摘一句结论。

## 5. 初学者术语表

| 术语 | 一句话 |
| --- | --- |
| 闭环 | 根据真实反馈修正或确认动作，而不是只发指令。 |
| 开环 | 不利用实际结果修正；例如只按时间估算走了多远。 |
| 看门狗 | 数据/控制长时间不更新时触发保护。 |
| 锁存 | 故障停下后不会自动被下一帧好数据解除。 |
| 预检 | 真正执行前核对依赖、状态、路径等条件。 |
| handoff / 交接 | 上一个控制者退出，下一个接管。 |
| staging / 作业前调整 | 把机身放到适合机械臂工作的姿态。 |
| footprint | 规划使用的机器人平面占用外形，不只是中心点。 |
| sweep / 扫掠 | 转身或移动过程中整个外形经过的区域。 |
| pose / 位姿 | 位置与朝向一起。 |
| TCP | 机械臂工具参考点；此处与网络TCP同缩写、不同含义。 |
| FK / IK | 关节到末端 / 末端到关节的计算。 |
| Z16 | 常见16位深度存储格式，实际米值还需深度比例。 |
| stale | 数据过旧，不能再作为当前安全依据。 |
| regression / 回归 | 修改后重测旧行为，防止修A坏B。 |
| commissioning | 分阶段上机调试验收，不是长期生产稳定性证明。 |

## 6. 以后如何维护这套教程

每次有重要修改，更新本章验证状态和相关章节，并保留原始诊断记录。变更日志最少记录：日期、代码、原因、测试、真机范围、剩余问题。

若新机械臂到货，优先重做第07章的模型/关节/固定约束与第08章的准备流程，再讨论复用旧演示参数。若USB3或无线改造完成，要加入实际链路速率、断流测试和完整任务证据，而不是只写“驱动已装”。

最重要的学习习惯：**把想要的动作、代码做出的决策、设备实际反馈和现场发生的事情分别记录，再把它们对上。**

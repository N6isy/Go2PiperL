# 11 · 测试与学习练习：先不让机器人动

[返回目录](README.md) · 上一章：[问题案例](10_REAL_ROBOT_TROUBLESHOOTING.md) · 下一章：[代码参数索引](12_CODE_PARAMETER_AND_STATUS_INDEX.md)

## 1. 把验证分成五层

| 层次 | 能证明什么 | 不能证明什么 |
| --- | --- | --- |
| 语法/静态检查 | 代码能解析，脚本语法正确，路径存在等 | 算法正确、依赖齐全、硬件正常。 |
| 纯逻辑单元测试 | 给定输入时状态转换和决策符合预期 | 真实传感器和执行器符合模拟输入。 |
| 在线只读检查 | 目前有新鲜数据、服务可达、状态可观察 | 运动中也稳定，或机构可达任意目标。 |
| 实时只规划 | 当前模型与起点下可找到路径 | 真实执行一定无接触。 |
| 单动作/完整任务实测 | 当次动作/流程实际通过 | 所有重启、负载和未来版本都稳定。 |

当前283项相关测试通过属于第二层；新右侧朝下动作通过属于第四/第五层中的单动作，不自动提升为新三轮已过。

## 2. 为什么策略代码尽量不直接控制硬件

例如[segmented_lateral_policy.py](../../segmented_lateral_policy.py)输入是时间、进度、偏角、速度，输出是阶段与原因；[forward_heading_control.py](../../forward_heading_control.py)输出速度建议，不创建ROS发布者。

这样可以在普通Python中构造“停稳刚好晚了0.1秒”的场景，而不用反复让Go2走到危险或耗电状态。执行器接口留在网关，便于逐层检查。

## 3. 离线练习前的环境原则

- 不启动任何含`--execute`的脚本。
- 不把未知诊断脚本当作纯测试；先阅读是否创建运动发布者。
- 只运行下面列出的测试。不要直接全仓pytest：其他模块可能依赖仿真、ROS或设备。
- 命令从`integration`目录运行，使用当前合适的Python环境；未安装pytest/numpy等时先核对环境，不盲目修改全局环境。

## 4. 练习一：读账本，理解三类循环

阅读[三轮测试](../../tests/test_three_object_mission.py)和[固定腕测试](../../tests/test_fixed_wrist_demo.py)。找到模拟监督器怎样输出目标与结果，而不运行任何真实任务。

运行示例（纯离线）：

```bash
cd /home/liuzeqi/EAI/main/Go2_Codebase/integration
env PYTHONPATH=..:. PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 \
  python3 -m pytest -q --tb=short \
  tests/test_three_object_mission.py tests/test_base_only_mission.py
```

预期理解：类别不可重复；不完整结果不能记一轮；固定腕模式不能声称真实载物成功；新任务不是旧账本续跑。

## 5. 练习二：理解横移计时冲突

```bash
env PYTHONPATH=..:. PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 \
  python3 -m pytest -q --tb=short \
  tests/test_segmented_lateral_policy.py \
  tests/test_lateral_completion_policy.py tests/test_lateral_drift_control.py
```

在测试中找“纠偏结束接近预算边界”“停车期间到位”“纠偏期间到位”。用纸笔画出阶段时间轴，解释为什么两个超时需要分别累计。

不要为了让测试绿而删掉断言；先用失败输入理解原缺陷，再确认修复保护了什么。

## 6. 练习三：夹爪朝右与朝下不是同一个目标

```bash
env PYTHONPATH=..:. PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 \
  python3 -m pytest -q --tb=short \
  tests/test_farther_front_geometry.py tests/test_fixed_wrist_demo.py \
  tests/test_d1_raw_feedback_guard.py
```

阅读`test_ground_facing_candidate_checks_gripper_and_camera_not_only_yaw`：它用URDF正向运动学，分别检查TCP +Z和RGB光轴。

回答：为什么只检查底座25°不够？为什么几何测试通过后，还需要现场确认相机画面和无接触？

## 7. 练习四：伪造“新鲜时间”为什么不等于新数据

阅读[test_d1_raw_feedback_guard.py](../../tests/test_d1_raw_feedback_guard.py)。区分相同原始序号重复到达、序号增长但角度不变、完全没新包三种情况。

机器人静止时角度不变很正常，所以不能靠“角度发生变化”才算新鲜；要看源帧是否确实更新。

## 8. 练习五：RGB-D协议与网络恢复

阅读[网络接收器](../../network_rgbd_source.py)、[格式测试](../../tests/test_network_rgbd_source.py)和[只读恢复测试](../../tests/test_watch_rgbd_recovery.py)。

需要理解：

- TCP是字节流，一次recv不保证对应一帧。
- 头部提供长度和格式，必须完整收齐并校验。
- 半帧不能拿来拼新的下一帧。
- 只读监听可以有限重连，不等于运动控制可以无条件恢复继续走。

部分网络测试使用本机回环端口，不连接Go2；环境限制端口时应如实记录，不把未运行测试写成通过。

## 9. 本次集成回归命令

截至本教程基线，下列相关组合实测为283项通过。以后文件增加导致数量变化很正常，记录自己的实际输出，不复制旧数字。

```bash
env PYTHONPATH=..:. PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 \
  python3 -m pytest -q --tb=short \
  tests/test_fixed_wrist_demo.py \
  tests/test_d1_raw_feedback_guard.py \
  tests/test_farther_front_geometry.py \
  tests/test_three_object_mission.py \
  tests/test_base_only_mission.py \
  tests/test_turn_clearance.py \
  tests/test_turn_completion_policy.py \
  tests/test_gateway_shutdown.py \
  tests/test_forward_heading_control.py \
  tests/test_segmented_lateral_policy.py \
  tests/test_lateral_completion_policy.py \
  tests/test_lateral_drift_control.py \
  tests/test_lidar_turn_clearance.py \
  tests/test_navigation_arm_state.py \
  tests/test_attended_sport_transition.py
```

部分测试通过AST提取实际网关方法并用替身运行，避免导入ROS或访问执行器。它比单纯匹配字符串更接近真实逻辑，但仍不覆盖真实中间件和硬件时序。

## 10. 建议的改代码流程

1. 保存首个故障的日志与版本，先写清期望和实际差别。
2. 选择最小相关模块，不顺手改所有阈值。
3. 增加能复现旧问题的测试，先确认旧实现失败。
4. 修改代码，让新测试及相关旧测试通过。
5. 检查启动参数实际传递；别只改未被使用的默认值。
6. 静止只读核验依赖与数据，必要时只规划。
7. 获当次现场许可后做一个受限动作，不自动扩成完整任务。
8. 再安排三轮；记录新版本是否真正通过。

不要同时修改速度、距离、精度、保护和状态切换，否则成功或失败都很难归因。

## 11. 进阶学习路线

| 阶段 | 目标 | 完成标准 |
| --- | --- | --- |
| 阅读 | 状态机、模块边界、日志 | 能解释一次失败在哪一层。 |
| 离线 | 修改纯策略与测试 | 能复现旧缺陷并保留安全判据。 |
| 观察 | 只读相机/反馈与现场对照 | 能识别旧帧、失联和坐标误用。 |
| 规划 | 理解URDF、FK和碰撞 | 能说明规划假设，不把模型当真值。 |
| 联调 | 有人监督的有限动作 | 有完整授权、数据、端点及退出记录。 |
| 集成 | 重启后三轮复现 | 有各轮证据、异常处理及明确剩余缺口。 |

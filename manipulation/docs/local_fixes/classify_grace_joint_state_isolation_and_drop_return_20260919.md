# 抓取超时竞争、关节话题隔离与自动返篮记录（2026-09-19）

## 1. 日志证据与根因

最近一次失败并不是“完全没有识别到黄色立方体”。`pick_object` 在
`target_detection_timeout_s=30.0` 到期时开始恢复，而 DetectTarget 在约 87 ms 后返回：

- `yellow_cube`；
- `confidence=0.963`；
- `depth_verified`；
- 距光轴中心约 `18.4 px`。

因此这是客户端硬截止与仍在运行的服务请求之间的竞争。与此同时，Go2 与 D1 位于同一
ROS domain，二者都使用 `/joint_states`。D1 MoveIt 日志持续收到 `FL_hip_joint` 等狗腿关节，
产生大量“不在 D1 模型中”的错误和额外回调负载，会放大 ARM64 板端的时序抖动。

## 2. 修改

1. `pick_object_server` 新增 `target_detection_grace_s=2.0`。正常检测不增加等待；只有请求已
   超过名义 30 秒且仍未完成时，才给它最多 2 秒收尾时间。
2. 真机 `real_system.launch.py` 在 D1 manipulation 子栈外使用 scoped remap：
   `/joint_states -> /d1/joint_states`。MoveIt、D1 控制器和任务节点共享新的 D1 专用话题，
   Go2 腿部状态不再进入机械臂模型。
3. Go2 任务网关相应改为订阅 `/d1/joint_states`，并保留命令行参数
   `--arm-joint-topic`。
4. 新增固定篮子返航：只有真实 `READY_CARRY/PAYLOAD_HELD/POSE_CARRY` 才发送地图目标；
   运输中载荷状态变化会取消导航。
5. 新增 `--commissioning-return-no-payload`，允许在不控制 D1 的情况下联调 Go2 的完整
   靠近、趴下、站起和返篮。该模式不伪造 D1 状态，也不执行投放。
6. 修复返航启动竞态：Nav2 在 launch 中延迟启动，返航客户端原先只确认目标话题存在，
   可能在规划和导航 Action 尚未就绪时过早发目标。现在必须同时确认暂停服务、
   `ComputePathToPose`、`NavigateToPose` 以及 `map -> base` 定位变换可用，最长等待 45 秒。
7. 联调模式到达篮子后不控制夹爪，只记录“假投放”，随后启动原四点拾取区的有界覆盖巡检；
   因篮子在拾取边界外，会先通过运输边界导航到巡检重入点 `(-1.10, 0.10)`。返篮任务网关
   继续使用较大的运输边界。真实持物模式到篮子后停止，不自动投放或巡检。

## 3. 返航边界与停靠点

- 地图：`trash_room_v1`；
- 篮子停靠位：`map (-1.878, 0.163, yaw=10.55 deg)`；
- 运输边界：四点矩形，覆盖原拾取四边形与篮子停靠位；
- Nav2 仍以代价地图和激光雷达负责墙体、临时障碍物避让；
- 到达停靠位后自动释放保持禁用。

## 4. 验证状态

- Python 与 shell 语法检查通过；
- ROS 2 能解析新返航 launch 的全部参数；
- Go2 边界算法确认四点边界合法，篮子停靠点与原拾取区四个角点均位于边界内；
- 巡检重入点同时通过拾取边界 `0.20 m` 余量和运输边界 `0.05 m` 余量检查；
- 相关离线测试 `57 passed`；
- D1 只读源码挂载编译通过：`7 packages finished`；
- 隔离 ROS domain 的完整交接契约测试通过；
- 由于本次审计时 `192.168.123.18:22` 连接超时，板端尚未同步、ARM64 重编译或执行真机。

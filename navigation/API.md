# Navigation API

## 稳定入口

```python
from go2_navigation import GarbageNavigationController, NavigationFrame

controller = GarbageNavigationController()
decision = controller.update(NavigationFrame(targets=targets))
```

控制器是有状态对象，一个机器人运行周期内应持续复用同一实例。新任务开始时调用 `controller.reset()`。

## 输入

`NavigationFrame`：

- `targets: tuple[TargetObservation, ...]`：当前帧可导航目标；
- `robot_pose: RobotPose2D | None`：可选世界位姿，为地图和全局跟踪预留；
- `obstacles: tuple[ObstacleObservation, ...]`：机器人坐标系障碍物；
- `timestamp_s: float | None`：可选时间戳。

`TargetObservation` 使用导航需要的稳定字段：类别、置信度、水平偏角、距离、感知状态、mask 大小、bbox 和图像尺寸。`source_id` 只要求当前帧唯一；跨帧 target ID 由控制器维护。

导航模块不接受 `vision.Detection3D`，避免和某个感知实现耦合。集成层负责显式转换。

## 输出

`NavigationDecision`：

- `command: VelocityCommand`：`forward_mps / lateral_mps / yaw_rate_rps`；
- `state: NavigationState`：`search / align / approach / approach_rgb_only / reacquire / completed`；
- `active_target_id` 与 `active_target_class`：当前锁定目标；
- `completion: CompletionEvent | None`：仅在完成发生的那一帧非空；
- `completed_count`：本次 controller 生命周期累计完成数。

消费方必须把 `completion` 当事件而不是持续状态：仿真可隐藏物体，真实系统可启动抓取或更新任务地图。

## Planner 扩展点

`NavigationPlanner` 接收：

```python
plan(
    frame=frame,
    target=active_target,
    state=state,
    desired_command=visual_servo_command,
) -> VelocityCommand
```

默认 `PassthroughPlanner` 不修改命令。后续避障实现应放在独立文件或子包中，通过依赖注入接入，不应把地图、传感器或 Isaac Lab 逻辑写进 `controller.py`。


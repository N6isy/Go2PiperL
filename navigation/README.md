# Navigation

本模块拥有 Go2 的高层导航逻辑：接收目标、机器人位姿和可选障碍物，输出机体速度命令。它不依赖 Isaac Lab、YOLO、RealSense 或 locomotion policy。

核心调用保持为：

```python
decision = controller.update(frame)
```

状态机负责搜索、锁定、对准、接近、近场完成保护和继续选择下一个目标。Simulator、真实机器人或其他集成程序负责把各自的感知类型转换成 `NavigationFrame`，并消费一次性的 `CompletionEvent`。完整字段见 [`API.md`](API.md)。

## 安装和最小示例

本模块没有第三方运行时依赖。可以在自己的环境中独立安装：

```bash
cd navigation
python -m pip install -e .
```

也可以在仓库内将 `navigation/` 加入 `PYTHONPATH`。最小调用示例：

```python
from go2_navigation import (
    GarbageNavigationController,
    NavigationFrame,
    TargetObservation,
)

controller = GarbageNavigationController()

frame = NavigationFrame(
    targets=(
        TargetObservation(
            source_id="det-1",
            class_name="bowl",
            confidence=0.93,
            bearing_deg=-8.0,
            distance_m=1.25,
            status="depth_verified",
            mask_pixels=420,
            bbox_xyxy=(220, 260, 310, 350),
            image_size=(640, 480),
        ),
    )
)
decision = controller.update(frame)
print(decision.state, decision.command.as_tuple())
```

一个机器人任务周期内必须复用同一个 controller 实例，否则会丢失目标锁定和累计完成状态。重新开始任务时调用 `controller.reset()`。

## 目录

```text
go2_navigation/
  models.py       稳定输入/输出 DTO
  controller.py   目标生命周期和视觉伺服状态机
  planner.py      避障/局部规划扩展接口
tests/
```

## 当前行为

```text
search → align → approach → completed
   ↑         ↘ reacquire ↗       │
   └────────选择下一目标───────────┘
```

- 没有目标时旋转搜索。
- 一旦选中目标就保持锁定，不因另一目标暂时更近而切换。
- 深度达到 0.46 m 并连续稳定两帧后完成；期望靠近距离为 0.42 m。
- 如果目标先到达图像下边缘或在近场消失，也会完成，防止继续前进把垃圾压到机身下方。
- 完成事件发出后立即清除锁定；下一帧优先选择视野里的其他目标，没有则恢复搜索。

完成事件本身不删除物体。仿真当前把相应 USD 移到地下；真实机器人可以把事件交给抓取流程。

## 输入输出边界

- `NavigationFrame.targets` 只接收当前帧中可以用于导航的目标。集成层应过滤视觉模块中 `accepted=False` 或没有水平偏角的结果。
- `source_id` 只需要在当前感知帧内唯一，跨帧目标 ID 由 controller 维护。
- `distance_m=None` 表示当前没有可靠深度；controller 会使用 RGB-only 近场策略，而不是伪造距离。
- `bbox_xyxy` 和 `image_size` 用于判断目标是否即将从图像下方消失。没有这些字段时仍可运行，但缺少下边缘保护。
- `CompletionEvent` 是只出现一帧的一次性事件。调用方应立即消费它，仿真可隐藏垃圾，真实系统可触发抓取或更新任务地图。
- 输出速度使用机器人机体坐标系和 SI 单位：前向、侧向速度为 m/s，偏航角速度为 rad/s。

当前 controller 采用类别、偏角和距离变化做轻量跨帧关联，并不等价于完整的多目标跟踪器。若后续要在物体不被实际移走的情况下永久忽略已完成目标，应给输入增加世界坐标或稳定实例 ID，而不是只依赖检测器的帧内编号。

## 调整靠近距离

所有参数集中在 `NavigationConfig`。默认期望距离为 0.42 m，距离完成阈值为 0.46 m，并要求连续两帧满足条件。实际目标可能先碰到 RGB-D 图像下边缘，此时 controller 会在最后一个可靠近场观测处完成，避免垃圾进入相机盲区或机身正下方。

```python
from go2_navigation import GarbageNavigationController, NavigationConfig

controller = GarbageNavigationController(
    NavigationConfig(
        desired_distance_m=0.37,
        completion_distance_m=0.40,
        completion_confirmation_frames=2,
    )
)
```

减小距离前应先用实机相机或 simulator 验证相机俯角、近距深度质量和图像下边缘位置。不要只降低 `completion_distance_m` 而关闭近场丢失保护。

## 避障扩展

实现 `NavigationPlanner.plan(...)` 并注入控制器即可：

```python
controller = GarbageNavigationController(planner=my_obstacle_planner)
```

状态机提供目标和期望速度，planner 可使用 `NavigationFrame.obstacles`、`robot_pose`、地图或局部代价地图返回安全速度，不需要修改 simulator 调用方式。

建议将新 planner 放在 `go2_navigation/planners/` 子包中，并遵循以下边界：

- controller 负责“当前追哪个目标”和目标生命周期；
- planner 负责“给定期望方向后怎样安全通过局部环境”；
- simulator 或实机集成层负责传感器类型转换、坐标变换和命令下发；
- planner 无法安全通行时返回停止或绕行动作，不要直接修改 simulator 场景。

添加新输入字段或 planner 后，应保留默认 `PassthroughPlanner` 的行为，并增加独立单元测试。

## 测试

```bash
cd navigation
PYTHONPATH=. python -m unittest discover -s tests -v
```

测试不需要 Isaac Lab 或 GPU。涉及 `solution.py` 适配、相机字段或完成事件消费的改动，还应按照 [`../simulator/README.md`](../simulator/README.md) 运行短闭环测试。

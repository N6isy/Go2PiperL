# 右侧黄色篮子真机投放验证记录

日期：2026-09-14

## 现场条件

- Go2 趴稳，周围运动空间清空，急停可用；
- D1 为 `READY_CARRY / PAYLOAD_HELD / CARRY`；
- 黄色篮子中心位于机械臂右侧约 40 cm，篮内为空；
- 黄色立方体由 D1 稳定夹持。

## 请求

```text
Action: /arm/tasks/drop_object
Type: d1_interfaces/action/DropObject
Target frame: base_link
Target point: x=0.00, y=-0.40, z=-0.20 m
```

本集成中机械臂右侧采用 `base_link` 负 Y。目标点表示篮子底部中心。

## 结果

Action 按顺序经过：

```text
CHECK_PRECONDITIONS -> PLAN_RELEASE -> MOVE_RELEASE
-> RELEASE -> RELEASE_HOLD -> STOWED
```

最终结果：

```text
success: true
outcome: 0
returned_to_stowed: true
final_task_state: 1
payload_state: 0
release_pose: approximately (0.005, -0.378, 0.035) m in base_link
release_yaw_degrees: 30.0
```

操作者目视确认黄色立方体确实落入篮中。随后独立读取
`/arm/task_status`，确认 `READY_STOWED / PAYLOAD_EMPTY / STOWED`，无故障码。

## 结论与边界

趴姿、右侧约 40 cm 的固定篮子投放链路已经完成真机验证，可作为连续任务第一版
的安全回退。该结果不能证明站姿投放可达；站姿版本必须先修正篮沿/释放高度语义，
再进行 plan-only 验证，最后才能有人值守实测。

# D1095 真机观察姿态碰撞与候选顺序修正（2026-09-12）

## 现象

集成到 Go2 后，D1095 的实测近 STOWED 关节反馈为：

```text
[0.0, -1.5516, 1.5638, 0.0, 0.0244, -0.0052]
```

任务状态管理器按 2 度容差将其识别为 STOWED，但 MoveIt 使用旧规划碰撞体时依次报告：

- `Link2 <-> Link5`；
- 修正该对后又报告 `Link1 <-> Link6`。

这会让观察姿态规划在起点检查阶段失败。旧候选顺序还会把集成平台上可行的观察姿态排到第 48～56 个，使动作在现场长时间停留于 `PLAN_OBSERVE`。

## 根因

旧的 `planning_description.py` 用单个轴对齐包围盒或圆柱替换上述四个连杆的 CAD 碰撞网格。折叠姿态附近，这些简单几何体填满了零件外形的空角，造成假相交。

离线 FCL 对历史失败反馈的结果：

| 碰撞对 | 旧规划几何体 | 原始 CAD 网格 |
| --- | ---: | ---: |
| Link2–Link5 | 穿透 0.221 mm | 间隔 0.768 mm |
| Link1–Link6 | 穿透 2.736 mm | 间隔 13.644 mm |

这不是允许碰撞矩阵缺项，也不应通过 SRDF 全局禁用，因为机械臂在别的关节组合下仍可能真的发生这两组碰撞。

## 修改

1. `d1_moveit_config/planning_description.py`
   - Link1、Link2、Link5、Link6 保留 URDF 中的 STL 碰撞网格；
   - Link6 上腕部相机支架和相机本体的两个碰撞盒继续保留；
   - 其他连杆继续使用快速规划几何体。
2. `d1_manipulation/config/observe_target.yaml` 与服务器默认值
   - 将经 plan-only 验证的 `(beta=0 deg, alpha=65 deg, distance=0.60 m)` 放到第一位；
   - 其余 440 个组合全部保留为回退候选。
3. 新增 `observation_candidate_diagnostic`
   - 枚举候选并记录起点碰撞、IK、目标碰撞和 OMPL 结果；
   - 不创建控制器客户端，不调用轨迹执行；
   - 必须通过 `arm_serial:=D1095` 加载本机专用 Joint1/Joint2 限位。
4. 新增规划描述测试，防止后续重新引入粗碰撞体。

## 验证结果

- 独立 `/tmp` 工作区完整编译通过；
- 65 项测试：0 error、0 failure、0 skipped；
- 使用 D1095 历史近 STOWED 起点，起点和精确 canonical STOWED 均无碰撞；
- plan-only 候选矩阵：

| 目标（base_link，m） | PLAN_OK | 第一条旧顺序可行候选 | 新首选是否可行 |
| --- | ---: | ---: | --- |
| `(0, -0.26, -0.20)` | 48 | 56 | 是 |
| `(0, -0.35, -0.20)` | 128 | 48 | 是 |
| `(0, +0.35, -0.20)` | 153 | 48 | 是 |

这里的 `PLAN_OK` 只说明软件模型找到无碰撞路径，不等于授权真机运动。

## Plan-only 复查命令

```bash
ros2 launch d1_workspace_analysis observation_candidate_diagnostic.launch.py \
  arm_serial:=D1095 \
  target_x_m:=0.0 target_y_m:=-0.35 target_z_m:=-0.20 \
  output_csv:=/tmp/d1_observation_candidates.csv
```

## 真机发布门槛

真机动作前必须重新确认 Go2 稳定、机械臂周围和目标路径清空、夹爪状态与任务状态一致、急停可立即触达，并先执行只到观察阶段的分段验证。任何碰撞、超限、反馈超时或相机数据不新鲜都应停止流程，不得连续重发动作目标。

## 2026-09-12 真机验证

- Go2 上的 ARM64 运行环境已在上述修改后重新构建，91 项测试全部通过；
- 无运动预检通过 D1095 关节限位、网络、腕部 RGB-D 和静止重力检查；
- 真机部署关闭了自动启动恢复，因此状态管理器最初停在 `INITIALIZING`。在操作者确认夹爪为空、工作区清空且机械臂位于近 STOWED 范围后，通过现有控制器恢复到标准 STOWED；随后状态正确变为 `READY_STOWED / PAYLOAD_EMPTY / POSE_STOWED`；
- 腕部 RGB 与对齐深度在当前 USB2 上行链路下均稳定在约 6 Hz；
- 黄色立方体位于机械臂左侧（`base_link +Y`）时，以粗略目标 `(0.00, +0.35, -0.20) m` 执行内部观察动作。新顺序的第 1 个候选（`beta=0 deg, alpha=65 deg, distance=0.60 m`）一次规划并执行成功，通过运动后的投影检查；夹爪未闭合，也未进入抓取阶段。

`/arm/internal/observe_target` 是开发用内部动作，不驱动公开任务状态机。它会让机械臂停在观察姿态，但 `/arm/task_status` 仍保留此前的 STOWED 状态样本。因此，独立观察验证结束后，在开始公开的完整抓取任务前，必须先通过文档规定的 STOWED 恢复命令返回标准姿态（或在标准 STOWED 下重启并完成状态验证），不能把这个旧状态样本当作真实关节姿态。

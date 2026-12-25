# PiPER-L 完整抓取轨迹离线碰撞诊断

## 范围

- 输入：2026-10-30 在 10 mm 下降后生成的 9 阶段、124 条关节指令离线方案。
- 不连接 CAN、SDK、相机，**不会移动机械臂或夹爪**。
- 读取并核验离线规划依赖文件的 SHA256，复用真实 PiPER-L 模型和当前注册的 D435i/支架。
- 在隔离 ROS_DOMAIN_ID=51 / ROS_LOCALHOST_ONLY=1 中启动 MoveIt。
- 对六段机械臂运动及三次夹爪变更后的定点，按最大 0.25° 插值做状态有效性检查。
- 世界物体：带 5 mm 上方保护的桌面、包围黄色方块水平投影且高于顶面 10 mm 的保守圆柱。
- 抬升和回放阶段：用固定于 `tcp_link` 的包围球作为**仅供诊断**的携物近似。只将两个原厂手指 link 标记为该附着体的可能触碰 link，不放开桌面、臂、相机及支架碰撞。

## 限制与禁止事项

1. 此报告**始终**为 `BLOCKED_FOR_HARDWARE`，不会生成实机执行清单。即使所有MoveIt状态都为valid，仍不能证明真机的TCP、接触力或物体抓稳。
2. 检测将保留任何碰撞失败。预期的手指与物体接触、放置时方块与桌面接触，都不会因为阶段名称就被自动豁免。如果查看到 `MOVEIT_INVALID_...`，需要分析接触link和阶段，而不是删掉碰撞模型或随意修改 ACM。
3. 对夹爪宽度变化仅做**前后状态筛查**，没有模拟夹爪指尖运动期间的连续碰撞或力控。
4. 附着方块使用包围球与名义TCP变换；物体坐标没有精确实物标定，不是实际抓取成功的证据。
5. USB线缆不在场景中，任何实机运动前仍须目视检查线缆与扫掠区。
6. 如果脚本报错，请保留 `.planner.log` 和终端报错，不修改现有 `run_bench_home.py`，不要尝试把此输出交给实机入口。

## 运行

将压缩包解压到原项目根目录，然后：

```bash
cd /home/liuzeqi/EAI/main/Go2_Codebase/manipulation/piper_l
/usr/bin/python3 -m py_compile \
  tools/check_full_grasp_moveit.py \
  tools/run_full_grasp_collision_screening.py

OUT="output/full_grasp_moveit_screen_$(date +%Y%m%d_%H%M%S).json"
/usr/bin/python3 tools/run_full_grasp_collision_screening.py \
  --proposal output/tabletop_full_grasp_20261030_120130.json \
  --object-report output/tabletop_20261030_fine4/current/analysis/report.json \
  --camera-profile output/tabletop_20261030_ready_a/analysis/plan_with_mount.camera.json \
  --output "$OUT"
```

检查返回每一阶段的 `invalid`、`geometry` 和总 `blockers`。输出文件记录各阶段最多5个失败位置的具体碰撞对象与角度。

## 完整抓取仍需解决

- 原厂夹爪使能、位控、夹持力、可靠的停止/保持机制验证；当前最后已知夹爪 flags=0。
- 允许接触的实际手指面与方块角点/桌面间隙核验。仅禁用全局物体碰撞不可接受。
- 夹爪启闭连续运动、接触力和目标丢失检测。
- 携物真实相对位姿及放置接触验证。
- 名义TCP、USB线缆、视觉目标及当前臂反馈的执行前检查。

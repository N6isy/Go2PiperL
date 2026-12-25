# PiPER-L 黄色方块一次性抓取流程：离线集成补丁

> 2026-11-02：下文保留为10月30日历史说明。旧`--descent-log/--descent-candidate`命令已不再是当前入口，固定124条指令和固定坐标依赖已移除。请按[当前D1流程迁移说明](D1_CUBE_MIGRATION_20261102_CN.md)使用新同步观测输入；旧历史轨迹不能直接用于真机。

这个包基于你提供的19份工程文件编写，**只新增文件，不覆盖现有已验证控制代码**。

## 当前覆盖的流程

1. 从第一次真实10mm下降成功日志中提取结束关节角（不会重复使用下降前角度）。
2. 基于已有PiPER-L URDF/TCP、方块顶面与桌面法向，在一次运行中生成完整动作候选：
   预抓取夹爪开度60mm → 接近到45mm → 18mm → 顶面下12mm候选夹持位 → 候选闭爪48mm → 抬到顶面上30mm → 原位放回 → 张开60mm → 退至55mm。
3. 全部运动阶段使用已有局部IK、`canonical_path`，关节步进不大于1°，检查模型TCP横漂及末端朝向误差。
4. 输出完整阶段清单和被动CAN状态审核报告，默认、永久**禁止硬件执行**。

**重要**：上述尺寸是规划候选，不是夹爪物理接触点的测量值。顶面下12mm并非保证可以安全夹持。候选48mm闭合宽度/夹持力尚未实机标定。真实夹爪使能位曾为0；必须先单独完成夹爪的使能、开合和力反馈验证，以及实际CAD指尖间隙检查。不存在可直接运行的实机 `--execute` 模式。

## 安装

在工程根目录解压（不覆盖任何原文件）：

```bash
unzip -n ~/Downloads/piper_l_full_grasp_offline_patch.zip
/usr/bin/python3 -m py_compile tools/plan_full_grasp_offline.py tools/check_full_grasp_readiness.py piper_l_task/full_grasp_offline.py
```

## 一次生成全流程离线候选

相机已静止、你此前已确认场景不变；此命令不读取相机，不开CAN。

```bash
/usr/bin/python3 tools/plan_full_grasp_offline.py \
  --descent-log output/tabletop_20261030_descent10_design_a/first_descent_retry_20261030_114638.jsonl \
  --descent-candidate output/tabletop_20261030_descent10_design_a/descent_candidate.json \
  --object-report output/tabletop_20261030_fine4/current/analysis/report.json \
  --output output/tabletop_20261030_full_grasp_offline_$(date +%Y%m%d_%H%M%S).json
```

此命令**可能因IK不收敛、几何不一致或关节限位而拒绝规划**。保留错误以供排查，不能放宽限位或执行未完成轨迹。

## 夹爪和整机条件（只读）

在使用既有`monitor_feedback.py`保存最新3秒CAN反馈后，运行：

```bash
/usr/bin/python3 tools/check_full_grasp_readiness.py \
  --feedback-log <最新的3秒CAN反馈jsonl> \
  --proposal <上一步的候选json> \
  --output output/full_grasp_readiness_$(date +%Y%m%d_%H%M%S).json
```

该审核永远不会签发实机执行授权。后续硬件全流程执行器必须另外实现和验证：

- 夹爪SDK初始化与限力命令的本机版本适配，确认状态0x40及力/开度反馈；
- 9个阶段的独立碰撞审查和明确的指尖-方块允许接触集合，禁止把整块方块从碰撞场景中简单删除；
- 抬升阶段把被夹方块加入附着碰撞模型；
- 真实指尖及TCP对齐/安全插入深度测量；
- 运行时新鲜反馈、视觉锁定、独占CAN控制、故障位置保持与人工接管；
- 完整状态机的仿真回归和风险评审。

**不要把离线 `command_joints_rad` 直接交给 `run_bench_home.py` 或自行写循环发 `move_j`。**

# 固定起点自动定位与无运动路径验证

用户确认 Go2 位于记录的篮旁固定开机脚印，机身朝向大致一致。D1 与前相机服务保持运行。

启动唯一一套 `front_basket_localization.launch.py`，`use_fixed_start=true`、RViz 开启。没有启动 Sport 运动桥、没有发送 NavigateToPose 或机械臂目标。

自动初始位置依据 `config/fixed_boot_pose.local.yaml`：map 坐标 (-1.99964, 0.12396) m，朝向 3.62493°。启动日志报告八次新鲜稳定地图匹配后 `FIXED BOOT LOCALIZATION READY`；`check_return_localization.py --timeout 75 --stable-seconds 3 --fixed-start` 通过，实读 (-1.909, +0.154, +3.8°)，平面差约 0.095 m。此次没有人工点击 2D Pose Estimate。

仅规划器启动 `return_plan_only.launch.py`，仅调用 ComputePathToPose：

| 路线 | 结果 |
| --- | --- |
| 当前读数 (-1.909, 0.154, 3.8°) → 巡检入口 (-1.10, 0.10, 10.55°) | PASS，12 点，0.80 m，全前进，无换向 |
| 保存的巡检入口 → 篮前预停靠点 (-1.75, 0.41, -86°) | PASS，13 点，0.82 m，约 0.81 m 倒行，一次换向 |

各路径点通过运输边界检查；未要求前进-only，因为用户允许合理倒行/换向。第二条使用显式保存的巡检入口作为虚拟起点，不代表机器人已走到那里，也不代表所有巡检位置均经过验证。

规划日志位于 `integration/output/localization_diagnostics/20261009_fixed_boot_plan/`。测试后仅关闭本次仅规划器，保留唯一定位与 RViz 供现场核对，不留额外 planner_server 与后续任务重复启动。

RViz 日志有 D1 mesh 缺包提示：本地未找到 `d1_constrained_description`，存在机械臂模型显示资源问题，不能等同于地图定位失败。自动定位检查通过仍需现场确认激光和地图一致；若已一致，无须手动重置定位。三类行走/抓取/投放验收尚未执行，须另外确认目标摆放与完整路线安全并授权。

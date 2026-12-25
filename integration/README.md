# Go2 (v19 RL) + PiPER-L 集成控制与开放世界抓取编排 (`integration/`)

> **日常真机操作请直接使用仓库根目录单终端总控脚本 `../go2piper.sh`**，完整操作手册见唯一权威文档：[../docs/GO2_PIPER_FULL_PATROL_OPERATOR_MANUAL_CN.md](../docs/GO2_PIPER_FULL_PATROL_OPERATOR_MANUAL_CN.md)。

## 核心现役模块

| 文件 / 目录 | 职责说明 |
| :--- | :--- |
| `open_trash/open_trash_mission.py` & `run_open_trash_mission.sh` | 开放世界多目标定额/清场总编排器、前视 YOLOE 检测流与 3D 锁 |
| `rl_utlidar_relay.py` | 只读双域雷达与状态中继（`Domain 0 -> TCP 19015 -> Domain 10 lo`），彻底隔绝 Nav2 发现风暴 |
| `rl_locomotion_bridge.py` | 50Hz RL UDP↔ROS2 桥接器（`Domain 10 / lo`），内置 `/go2_rl/stand_up` 机械臂贴背硬联锁 |
| `rl_chassis_actions.py` | RL 模式底盘短距靠近、直线返篮快车道（`direct-return-basket` + `/scan` 防撞）与黄篮分级防撞精停 |
| `patrol_waypoint_runner.py` | 确定性视点巡检执行器（2 帧 3D 一致快锁 + 双通道瞬时急停 + 黄篮与边界过滤） |
| `run_commissioning_return_only.sh` & `piper_basket_drop.py` | 携物返篮（直线快车道优先，遇障自动回退 Nav2）与板端异常原子收臂投篮 |
| `task_dashboard.py`、`run_task_dashboard.sh`、`dashboard/` | 纯只读任务监看台（`:8765`，支持 `--rl` 隔离域）与 2D 游戏风战术小地图 |
| `piper_return_guard.py` | Go2 12 路电机热安全门禁与 PiPER-L 贴背平衡姿态核验 |
| `front_basket_localization.launch.py` | `lab_full_v1` 纯定位启动文件（RL 模式下务必传 `use_rl_odom:=true`） |
| `config/` | `cyclonedds_local_lo.xml`、`cyclonedds_wireless.xml`、`lab_full_v1_patrol_boundary.json`、`real_mission.local.yaml` |

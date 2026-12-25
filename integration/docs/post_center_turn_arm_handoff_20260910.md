# 居中后转向—机械臂交接修改记录（2026-09-10）

## 问题

旧网关在目标连续居中后固定前进 `0.22 m`，随后按固定时长执行卧倒、等待、起身和重新
搜索。该流程存在三个问题：

1. 额外直行会改变已经建立的目标相对距离；
2. 没有把物体转到机械臂侧向工作区；
3. 起身只依赖定时器，不知道机械臂是否真的抓稳物体。

## 修改后的状态机

```text
follow
  -> centered_confirming（连续 3 s）
  -> 读取最新左右可见深度余量
  -> side_turn_left / side_turn_right（yaw 里程计闭环 90°）
  -> STOPMOVE + STANDDOWN
  -> lying_down
  -> waiting_arm_pick
  -> 观察到 PICKING
  -> 确认 READY_CARRY + PAYLOAD_HELD
  -> STANDUP -> BALANCESTAND -> payload_transport_ready（停车等待）
```

转向时 `+yaw` 为左转，`-yaw` 为右转。系统先排除雷达扫掠或相机近场余量不足的一侧，
然后优先选择雷达扫掠净余量更大的一侧；雷达结果接近时再比较相机可见余量，仍相近才
优先左转。左转后原本位于正前方的物体位于机身右侧，右转后位于机身左侧。

## 安全门槛

- 取消旧版固定前进命令；转向阶段的线速度始终为零；
- 使用 `/utlidar/cloud_deskewed` 的 360° 点云，把 odom 点转换到当前机身坐标系，并以
  `0.96 m × 0.50 m` 矩形 footprint 分别扫描左右 90° 旋转；扫掠净余量默认至少
  `0.12 m`；
- 前相机可见余量门槛默认 `0.75 m`，作为近场第二道判断；
- 转动过程中持续检查所选方向；相机余量降到 `0.45 m`、雷达剩余扫掠净余量降到
  `0.06 m` 以下，或任一数据过期即立即停止；
- 目标转角 `90°`、完成容差 `3°`、超时 `12 s`；
- 转向期间平移漂移超过 `0.10 m`，或实际 yaw 方向相反时锁存停止；
- 交接前必须发现 `/arm/task_status` 发布者并已收到其 retained 状态，且机械臂为
  `READY_STOWED + PAYLOAD_EMPTY`；等待抓取时若发布者消失则保持卧倒并停止；
- 抓取失败、机械臂 `FAULTED`、未开始或未结束超时，机器狗保持卧倒并停止；
- 只有 `PICKING` 被观察到且随后到达 `READY_CARRY + PAYLOAD_HELD` 才起身。
- Go2 原生 Sport DDS 使用 Domain 0，因此网关与机械臂本地配置统一为
  `ROS_DOMAIN_ID=0`；禁止让机械臂继续留在 31 后直接联动。

## 当前避障能力边界

方向主判断来自 Go2 360° 雷达点云的完整旋转扫掠检查，前向 D435 深度仅作为近场第二道
保护。雷达检查会排除当前 footprint 内的机身自反射和明显地面点，并在每 5° 姿态上计算
障碍表面到 footprint 的距离。不过 footprint 和高度带仍是候选工程参数，尚未用安装 D1
后的标准障碍物做真机标定，因此它是保守安全门控，不等同于经过认证的防碰撞系统。

## 涉及文件

- `integration/go2_sport_task_gateway.py`：转向、卧倒、机械臂状态握手、起身状态机；
- `integration/turn_clearance.py`：左右可见深度余量和方向选择；
- `integration/lidar_turn_clearance.py`：odom 点云转机身坐标及左右 footprint 扫掠检查；
- `integration/trash_collection_pipeline.py`：随命令记录并发送余量；
- `integration/sinks.py`：UDP 协议增加 `visible_turn_clearance`；
- `integration/run_go2_task_gateway.sh`：新的直接配置参数；
- `integration/build_gateway_interfaces.sh`：为宿主机单独构建 `d1_interfaces`，避免复用容器内
  `/workspace` 符号链接；
- `integration/tests/test_turn_clearance.py`：深度分区、方向选择和失败关闭测试。
- `integration/tests/test_lidar_turn_clearance.py`：坐标转换和左右 footprint 扫掠单元测试。

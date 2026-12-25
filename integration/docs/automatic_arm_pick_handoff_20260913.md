# Go2 趴下后自动触发 D1 抓取（2026-09-13）

## 修改目标

将联合流程从“Go2 趴下后等待操作员手工发送机械臂抓取命令”改为：

```text
目标居中 3 s
-> 前进 0.20 m
-> 安全选择方向并转 90 deg
-> 朝目标所在侧横移 0.12 m
-> Go2 趴下并稳定
-> 网关自动发送一次 PickObject(stop_after=4)
-> Action Result 成功且状态为 READY_CARRY/PAYLOAD_HELD
-> Go2 站起；D1 保持 CARRY，不自动投放
```

## 实现内容

1. `go2_sport_task_gateway.py` 负责 Go2 运动状态机；到抓取交接点后启动一次性的
   `d1_pick_action_worker.py`；
2. `run_go2_task_gateway.sh` 默认启用 `--auto-arm-pick`；
3. 根据避障转向后记录的目标侧自动选择 D1 种子：
   - 机械臂左侧：`base_link (0.00, +0.35, -0.20) m`；
   - 机械臂右侧：`base_link (0.00, -0.35, -0.20) m`；
   狗头 RGB-D 三维点同时冻结到 `odom`，趴下后重新换算侧向距离；通过
   `0.25～0.55 m`、符号和前后偏差门限时替代固定 Y，否则安全回退到上述固定值；
4. 自动目标固定使用 `GRASP_AND_CARRY`，同一个交接阶段最多发送一次；
5. Action 拒绝、异常、失败、最终状态不是 CARRY 或载荷不是 HELD 时锁停，不自动重试；
6. Go2 站起需要双重确认：成功的 Action Result，以及
   `/arm/task_status == READY_CARRY/PAYLOAD_HELD`；
7. 抓取成功后不发送 DropObject，机械臂持续保持 CARRY；
8. 网关额外订阅 `/joint_states`。在最终前进和自动抓取前，Joint0～5 必须有 1 秒内的新鲜
   反馈，并处于 canonical STOWED 的 2 度容差内。这防止内部观察接口留下旧 STOWED 状态时
   误触发运动。
9. 真机发现 Go2 主网关使用 CycloneDDS、D1 容器使用 Fast DDS。二者能互相发现 Action，
   但 CycloneDDS 客户端的 `send_goal` 在真机上没有得到响应。主网关不能整体切换成 Fast DDS，
   因为实测该模式收不到 Go2 SportModeState 和雷达数据。因此采用双进程双 RMW：
   - 主网关保持 CycloneDDS，继续负责 Go2、雷达和安全状态机；
   - 一次性工作进程使用 `rmw_fastrtps_cpp`，只负责 D1 PickObject Action；
   - 工作进程退出码和 `/arm/task_status` 必须同时确认成功，Go2 才能站立。
10. 增加 `--resume-lying-arm-pick left|right`，只用于操作员已经确认 Go2 趴稳、夹爪为空、
    机械臂真实位于 STOWED 的中断恢复。恢复入口仍执行状态和关节门禁，不会盲发目标。

## 非真机验证

- Python 与 Bash 语法检查通过；
- integration 单元测试：30 项全部通过；
- navigation 单元测试：14 项全部通过；
- ROS 消息与 Action Python 导入契约通过；
- 在隔离的 `ROS_DOMAIN_ID=99` 上使用假 D1 Action Server 回放完整交接段通过：
  - 记录前进 `0.200 m`；
  - 选择左转并记录 `90.0 deg`；
  - 转后向右（稍微靠近右侧目标）横移 `0.120 m`；
  - 趴下稳定后只收到一个 `GRASP_AND_CARRY` 目标；
  - 左转后的目标侧为右，自动种子为 `y=-0.35 m`；
  - 假服务器发布 `PICKING -> READY_CARRY/PAYLOAD_HELD` 并返回成功后，网关才进入站起阶段。
- 将该回放改为与生产程序一致的单线程 executor 后通过；并允许直接观察到
  `READY_CARRY/PAYLOAD_HELD` 时补偿可能丢失的短暂 `PICKING` 状态。
- 在隔离的 `ROS_DOMAIN_ID=98`、Fast DDS、本机回环网络上验证一次性工作进程：服务发现、
  goal accepted、完整结果校验和“只发送一个目标”均通过。

该验证没有加入任何 Unitree Sport 命令订阅者，也不使用真机的 Domain 0。因此它证明软件
状态机和 ROS Action 接口按预期衔接，但不能代替低速、空旷场地的真机验收。

## 真机测试门槛

第一次联合真机测试前必须：

1. 将机械臂真实恢复到 canonical STOWED；
2. 确认 `/arm/task_status` 为 `READY_STOWED/PAYLOAD_EMPTY`；
3. 确认 `/joint_states` 连续更新；
4. 确认腕部 RGB 和 aligned depth 连续出帧；
5. 确认 T5 启动时打印 `AUTOMATIC D1 PICK ENABLED`；
6. 清空前进、转身扫掠、横移和机械臂工作区；
7. 操作者持有急停；首次运行不得离开设备。

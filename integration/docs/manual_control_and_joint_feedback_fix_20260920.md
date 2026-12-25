# 遥控延迟与 D1 关节反馈修复记录（2026-09-20）

## 现场现象

1. `--commissioning-return-no-payload` 在目标居中后停止，报 `arm_joint_feedback_unavailable_before_final_forward`；
2. 旧导航任务结束后，遥控器久置再操作有延迟，行走和转向手感改变；
3. 用户误以为新增碰撞检测直接改变了 Go2 步态。

## 根因

- 板端 D1 服务被管理器复用，但该进程早于 `/d1/joint_states` 隔离修改启动，仍只发布旧 `/joint_states`。网关保持 STOWED 安全门，因此在缺少物理关节反馈时正确停止。
- `go2_exploration_safety` 曾以 `request_avoidance_on_start: true` 启动 Unitree FreeAvoid。FreeAvoid 是固件持久模式，而旧安全节点退出时只发 STOPMOVE，没有关闭 FreeAvoid。
- 自动任务运行时视觉网关/导航桥也会发布 Sport 命令。此时用遥控器会形成多个控制源，表现为响应被覆盖，并不代表遥控器硬件故障。

## 源码修改

1. `go2_sport_task_gateway.py`
   - 正式订阅 `/d1/joint_states`；
   - 同时兼容 `/joint_states`；
   - 只有消息包含完整、有限值的 `Joint0..Joint5` 才更新安全门；
   - ACK 和日志记录实际反馈来源。
2. `manage_go2_board_services.sh`
   - D1 READY 后检查 `/d1/joint_states`；
   - 旧运行时给出明确警告，不再把问题误报成目标或碰撞故障。
3. `drop_return_navigation.yaml`
   - `request_avoidance_on_start` 改为 `false`；
   - Nav2 代价地图、边界和路径检查保持不变。
4. `restore_go2_manual_control.py`
   - 只发布 API 2048 `{"data":false}`；
   - 必须提供 `--confirm GO2_ATTENDED`；
   - 不包含 MOVE、STOPMOVE、站立或趴下 API。
5. `run_integrated_real_task.sh`
   - 增加显式人工恢复入口；
   - 返航开始前规范化 FreeAvoid OFF；
   - 返航清理时再次请求 OFF；
   - 自动控制与手持遥控的控制权边界写入帮助和手册。

## 没有做的事情

- 没有降低或绕过机械臂 STOWED 容差；
- 没有删除视觉/LiDAR 转向安全检查；
- 没有关闭 Nav2 障碍层；
- 没有在无人监管状态下启动真机、改变姿态或发送运动命令。

## 本地验证

```text
bash -n: passed
python3 -m py_compile: passed
isaaclab integration test suite: 40 passed
navigation controller test suite: 14 passed
```

后续返航导航、STOPMOVE 竞争和自适应起步修改另见
[`return_navigation_fix_20260920.md`](return_navigation_fix_20260920.md)。本轮真机验收必须
等操作员到场且 Go2 已站稳：先请求 FreeAvoid OFF 并小幅遥控验证，再执行返篮单段
联调。Go2 处于趴下状态时禁止运行返篮单段命令。

# 真机投放 Action Goal 响应超时修复

日期：2026-09-08

## 现场现象

D1095 在开发机通过 `wlp4s0` 与安装在 Go2 上的机械臂通信。黄色立方体抓取完整成功，
任务状态从 `PICKING` 进入 `READY_CARRY`，夹爪也已确认持有物体。随后调用
`/arm/tasks/drop_object` 时，机械臂一直停在 CARRY，客户端没有收到 Goal accepted 或
Result。再次发送投放请求只得到并发任务拒绝。

本次 ROS 日志中的决定性证据为：

```text
Arm task transition: READY_CARRY --event=5--> DROPPING phase=CHECK_PRECONDITIONS
Failed to send goal response ... (timeout): client will not receive response
Rejecting concurrent drop_object goal
```

日志同时确认，投放阶段没有发出新的关节轨迹。后续所有节点在启动终端收到 `SIGINT` 后
退出。因此这不是释放轨迹规划失败、关节初始姿态错误或夹爪执行失败。

## 根因

`drop_object_server` 原先在 ROS 2 Action 的 Goal 回调中执行同步
`task_state_client_.apply(START_DROP)`。该调用最多等待另一个 ROS 服务返回，之后 Goal
回调才向客户端发送接受响应。

现场链路使用 Wi-Fi，之前已观察到约 `42 ms` 的单包延迟尖峰。在通信或调度出现抖动时，
状态机服务可能已经成功将任务切换为 `DROPPING`，但 Action 中间件无法及时发送 Goal
响应。由于 `drop_executing_` 也在 Goal 回调中提前置位，而真正的执行线程尚未建立，系统
会遗留一个永远不会自动清除的“投放正在执行”标志。客户端表现为一直等待，后续 Goal
则全部被判定为并发请求。

## 本地修复

修改 `src/d1_manipulation/src/drop_object_server.cpp`：

1. Goal 回调只验证 `frame_id`，不再执行服务调用或修改并发状态，立即返回
   `ACCEPT_AND_EXECUTE`；
2. 在 accepted 回调中原子占用 `drop_executing_`，并立即创建独立执行线程；
3. 将 `START_DROP` 状态预留移到 `execute()`，由 `ExecutionGuard` 覆盖；
4. 状态预留失败时调用 `abortBeforeTaskStart()`，返回 `failed_state=REQUEST` 和状态机的
   实际状态，不错误地进入投放故障恢复；
5. 并发 Goal 在 accepted 阶段得到明确的 aborted Result；
6. 执行线程的所有正常返回、失败返回和异常路径都会析构 `ExecutionGuard`，清除
   `drop_executing_`。

这一修改没有放宽 MoveIt 碰撞检查、关节限位、轨迹容差或机械臂反馈要求，也没有修改
投放轨迹及夹爪动作。

## 回归保护

`test_gripper_profiles.py` 新增源码契约测试，要求：

- Action Server 注册回调中不得调用 `task_state_client_.apply`；
- `START_DROP` 必须位于 `execute()` 的 `ExecutionGuard` 之后；
- 状态预留必须发生在第一条 `CHECK_PRECONDITIONS` Feedback 之前；
- 预留失败必须通过 `abortBeforeTaskStart()` 返回；
- `ExecutionGuard` 析构时必须清除并发标志。

建议验证命令：

```bash
cd /workspace
colcon build --symlink-install --packages-select d1_manipulation
colcon test --packages-select d1_manipulation --event-handlers console_direct+
colcon test-result --verbose
```

## 真机重新验证要求

重新测试前必须人工清空夹爪、将机械臂恢复到 STOWED，并重新启动完整控制栈。不得从上次
残留的 CARRY 姿态直接重启并假定夹爪为空。验证时检查投放命令应立即显示 Goal accepted，
随后依次进入 `CHECK_PRECONDITIONS`、`PLAN_RELEASE`、`MOVE_RELEASE`、`RELEASE` 和
`STOWED`。如机械臂进入 `FAULTED`，不得重复发送投放 Goal。

Wi-Fi 仍然不是正式机械臂实时控制的推荐链路。本修复消除了 Action Goal 回调的同步阻塞，
但不能消除 Wi-Fi 对后续关节指令和反馈造成的丢包、延迟与执行超时风险。

## 本地验证记录

2026-09-08 在现有 AMD64 开发容器中完成以下验证，期间未启动真机控制：

- `git diff --check`：通过；
- 新增的 Goal admission 契约测试所在文件：14 项全部通过；
- `d1_manipulation` 重新编译成功；
- `d1_manipulation` 完整测试：91 项、0 错误、0 失败；
- 无界面黄色立方体完整验收通过：抓取进入 CARRY，投放 Goal 正常进入执行线程，依次完成
  `CHECK_PRECONDITIONS`、`PLAN_RELEASE`、`MOVE_RELEASE`、`RELEASE`、`STOWED`；
- 仿真最终输出：

```text
DROP SUCCEEDED: yellow_cube is stable inside bin at (0.195,0.316,-0.214)
ACCEPTANCE PASSED: yellow_cube picked, carried, released into bin, and arm stowed.
```

保留日志目录：`/tmp/d1_pick_drop.QmBRnQ`。

以上结果证明代码可编译、状态机正常、仿真完整流程无回归；真机 Wi-Fi 链路上的原始响应
超时场景仍需在清空夹爪并恢复 STOWED 后单独验收。

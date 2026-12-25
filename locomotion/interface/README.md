# Go2 真机 Policy 控制接口

本目录提供一个可被视觉、导航或其他 Python 代码直接调用的真机控制接口。调用方只需创建
`Go2ControlConfig`，然后持续输入本体坐标系速度；不再需要逐阶段输入终端口令或命令行参数。

公共接口位于 `go2_control.py`，已审计的部署实现、当前模型及 Unitree SDK 位于
`runtime/`。导入模块不会连接 DDS，也不会向机器狗发送命令。

## 能力和安全边界

- 支持 `vx` 前进/后退和 `wz` 左右转，单位分别为 `m/s`、`rad/s`；
- 保留 `send_velocity(vx, vy, wz)` 三轴签名，但当前模型不支持横移，非零 `vy` 会明确报错；
- 第一次 `start()` 会读取真机状态：已经处于稳定训练站姿时直接接管，否则自动执行
  `StandDown → ReleaseMode → FixStand → policy`；
- policy 接管后默认保持零速度 3 秒，再接受外部速度，避免首个非零命令直接进入刚接管的策略；
- 上层命令超过默认 `0.5 s` 未刷新时，底层 watchdog 自动把期望速度归零；
- `stop(reason)` 锁存零速，但继续使用 policy 保持站立；`close()` 才退出 LowCmd 并进入被动阻尼；
- 当前硬上限为 `|vx| <= 0.5 m/s`、`|wz| <= 0.3 rad/s`，可以在 Config 中进一步降低，不能提高；
- `harness_control` 只用于有支撑/吊架的 Wi-Fi 冒烟测试；正式落地测试必须使用
  `control` 和有线直连。

这不是“可以无人看护直接上真机”的保证。首次运行必须有可靠吊架或保护场地、物理急停、
旁站操作员，并先完成下面的 MuJoCo 门禁。

## 安装与 MuJoCo 门禁

进入 CPython 3.10 环境。脚本始终使用当前 shell 中的 `python`，没有硬编码用户目录或
Conda 环境；固定版本依赖会安装到 `runtime/.python_deps/`，不会修改其他项目：

```bash
cd /path/to/Go2_Codebase/locomotion/interface
python --version                         # 必须是 3.10.x
./install_dependencies.sh
python runtime/run_sim2sim_gate.py
```

门禁会验证站立、前进、转向、停止、动作阈值和部署源文件哈希，并生成
`runtime/logs/sim2sim_gate_latest.json`。报告必须为 PASS、对应当前模型和当前代码，并且不超过
7 天；否则真机控制会拒绝启动。运行日志位于 `runtime/logs/`，该目录按仓库规则不提交。

当前固化模型：

```text
model SHA256:  393e8cbc0dcf5ca69ce4ef7a77550ff54e42f1791c3efe0f4556df883e0148cf
weights SHA256: 3ba2c36ece5239282c2ce054add674b7289c4f42f1087869be1717ab7d6eb1e4
```

## 最小调用示例

从 `Go2_Codebase` 根目录运行 Python：

```python
import time

from locomotion.interface import Go2ControlConfig, create_go2_controller


config = Go2ControlConfig(
    network_interface="enp3s0",       # `ip -br link` 查询；正式模式必须有线
    robot_ip="192.168.123.20",        # 只用于辅助 ping，DDS 使用上面的网卡
    run_mode="control",               # 吊架 Wi-Fi 测试才使用 harness_control
    safety_confirmed=True,             # 保护、急停、场地、操作员均已就绪
    command_timeout_s=0.5,
    policy_settle_seconds=3.0,
    max_forward_mps=0.10,              # 首次落地建议从更低上限开始
    max_yaw_rate_rps=0.20,
)

controller = create_go2_controller(config)  # 尚未连接真机

try:
    controller.start()                       # 自动判定是否需要初始化

    # 调用频率必须快于 command_timeout_s；示例为 10 Hz。
    for _ in range(30):
        controller.send_velocity(0.10, 0.0, 0.0)
        time.sleep(0.1)

    for _ in range(20):
        controller.send_velocity(0.0, 0.0, 0.15)
        time.sleep(0.1)

    controller.stop("task_complete")         # 零速锁存并继续站立
    print(controller.status())
finally:
    controller.close()                       # 退出 policy，进入被动阻尼
```

也可以使用上下文管理器；退出 `with` 时一定执行 `close()`：

```python
with create_go2_controller(config) as controller:
    controller.send_velocity(0.05, 0.0, 0.0)
```

## 给上层模块的稳定接口

```python
controller.send_velocity(vx_mps, vy_mps, wz_rps)
controller.stop(reason)
controller.status()
controller.reset_stop()
controller.close()
```

`stop()` 的锁存不会被下一条普通速度自动解除。只有调用方明确执行 `reset_stop()` 后才能继续；
底层已经进入 `fault` 时不能复位，必须 `close()` 并创建新实例。不要把 `close()` 当作普通停车，
因为 LowCmd 释放后机器狗进入被动阻尼，可能变软或趴下。

`send_velocity()` 返回请求值、实际限幅值及 `clipped`；`status()` 返回 `phase`、`running`、
`error`、LowState 新鲜度、姿态/温度诊断、停止锁存和 policy 稳定状态，可直接序列化为 JSON。

## 测试公共接口

单元测试使用假的底层控制器，不连接真机：

```bash
cd /path/to/Go2_Codebase
python -m unittest locomotion.interface.tests.test_go2_control -v
```

真机启动失败时首先检查 `status()["error"]` 和 `runtime/logs/`。出现 LowState 超时、动作超过
终止阈值、姿态/温度异常或通信 watchdog 故障时，不要提高阈值绕过；先回到 MuJoCo 和吊架
复现并定位输入观测、模型输出及网络连续性。

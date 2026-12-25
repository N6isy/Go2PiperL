# 视觉导航—真机运控接口（候选 v0.2）

本文用于泽琦负责的视觉导航模块与真机 locomotion/policy 控制脚本对接。当前已经使用
Unitree Sport API 临时执行端完成真机验证，但该执行端不是最终 policy 接口。本文固定
数据含义、安全规则和任务握手；拿到师兄的新脚本后只替换薄适配层。

## 1. 双方职责

视觉导航侧负责：

1. 从 D435i 获取 RGB-D；
2. 检测并跟踪垃圾目标；
3. 生成机器人本体坐标系下的高层速度期望；
4. 对非有限值、速度上限、感知超时和任务完成进行安全监督；
5. 发出明确的停止请求和停止原因。

运控侧负责：

1. 接收高层速度期望并转换为 policy 的实际输入；
2. 明确处理物理速度、归一化指令和 policy 训练指令范围之间的映射；
3. 执行 policy 推理并向 Go2 输出底层动作；
4. 实现独立的命令超时、急停、退出归零和异常归零；
5. 返回运行状态，便于集成层判断是否可继续发送任务。

视觉导航侧不直接构造关节动作；运控侧不负责从检测框重新计算目标方向或距离。

## 2. 坐标与单位

高层速度统一使用机器人本体坐标系和 SI 单位：

| 字段 | 单位 | 候选约定 |
|---|---:|---|
| `forward_mps` | m/s | `+X` 向前，负值向后 |
| `lateral_mps` | m/s | `+Y` 向左，负值向右 |
| `yaw_rate_rps` | rad/s | `+Z` 左转（逆时针），负值右转 |

视觉模块的 `bearing_deg` 定义为目标在图像右侧为正、左侧为负；当前导航控制器使用
`yaw_rate_rps = -K × bearing`，因此右侧目标产生负角速度、左侧目标产生正角速度。

上述符号与仿真 `[vx, vy, wz]` 一致，但真机接入前仍须用低速点动分别验证三轴符号。
如果师兄脚本的符号或轴顺序不同，只允许在运控适配层做一次显式映射，不修改视觉或导航
模块的定义。

## 3. 每周期输入给运控侧的数据

推荐使用如下逻辑载荷；Python 中现有对应对象为
`integration.safety.SupervisedCommand`：

```json
{
  "schema_version": "go2_locomotion_command/0.1",
  "sequence_id": 1234,
  "monotonic_time_s": 4567.890,
  "command": {
    "forward_mps": 0.30,
    "lateral_mps": 0.00,
    "yaw_rate_rps": -0.25
  },
  "navigation_state": "approach",
  "active_target_id": 7,
  "active_target_class": "yellow_cube",
  "stop_requested": false,
  "stop_reason": null,
  "safety_latched": false,
  "limited": false
}
```

字段优先级和用途：

| 字段 | 必需 | 运控侧用途 |
|---|---|---|
| `sequence_id` | 是 | 检查重复、乱序或长时间没有新命令 |
| `monotonic_time_s` | 是 | 判断命令新鲜度；不得使用系统日期计算超时 |
| `command` | 是 | 经过安全监督后的最终 `[vx, vy,wz]`，这是唯一可执行速度 |
| `stop_requested` | 是 | 为 `true` 时无条件覆盖 `command`，立即进入停止流程 |
| `stop_reason` | 是 | 日志和故障定位；无停止时为 `null` |
| `safety_latched` | 是 | 表示停止已锁存，不能因下一帧出现目标而自行恢复 |
| `navigation_state` | 建议 | 诊断当前处于搜索、对准、接近还是完成阶段 |
| `active_target_*` | 建议 | 只用于日志，不参与低层 policy 计算 |
| `limited` | 建议 | 表示导航原始指令是否被安全层限幅 |

完整日志还包含 `raw_command`，它仅供诊断，**禁止运控侧执行 `raw_command`**。

## 4. 状态含义

| 状态 | 含义 | 常见输出 |
|---|---|---|
| `search` | 当前无目标，旋转搜索 | `vx=0, vy=0, wz≠0` |
| `align` | 目标偏角较大，先原地对准 | `vx=0, vy=0, wz≠0` |
| `approach` | 有可靠深度，边对准边接近 | `vx≥0, wz` 可非零 |
| `approach_rgb_only` | 暂无可靠深度，低速谨慎接近 | 小幅 `vx` 和 `wz` |
| `reacquire` | 短暂丢失锁定目标 | `vx=0, wz≠0` |
| `completed` | 到达事件，仅出现一次 | 全零并同时请求停止 |
| `stopped` | 安全停止已锁存 | 全零 |

运控侧不应根据状态自行生成另一套速度；状态只用于选择是否允许动作、记录日志或调整内部
停止方式。实际速度始终以安全后的 `command` 为准。

## 5. 必须遵守的安全规则

1. `stop_requested=true` 的优先级最高，忽略所有非零速度并执行停止；
2. 输入超时、进程退出、反序列化失败、出现 NaN/Inf 或 policy 异常时都必须输出零动作；
3. 停止是锁存状态，不允许因收到下一条普通速度自动恢复；恢复必须走显式的新会话/复位；
4. 收到 `completed` 后先确认机器狗停止，再通知上层进入抓取阶段；
5. 运控侧必须有独立于视觉侧 `2.0 s` 感知超时的短周期命令 watchdog；具体阈值由师兄
   根据 policy 推理频率确定；
6. 正常关闭时先持续发送/执行零指令，再释放 Unitree 通信资源；
7. 第一轮联调只允许抬腿架空或空旷场地低速测试，并保留物理急停。

## 6. 当前已经验证的输出范围

D435i 真机已经覆盖 `search / align / approach / reacquire / stopped`。当前交接逻辑在近场
连续居中确认后先前进 `0.20 m`，再综合 360° 雷达扫掠空间与相机近场余量选择一侧原地
转约 90°；里程计确认后横移 `0.12 m`，STOPMOVE 并卧倒。机械臂实际经历
网关随后自动发送一次 `PickObject(stop_after=4)`；只有 Action Result 成功且机械臂实际经历
`PICKING -> READY_CARRY/PAYLOAD_HELD` 后才允许机器狗起身，并进入
`payload_transport_ready` 停车状态，等待后续投放导航接管。当前正式实机安全限幅为：

| 项目 | 已观测结果 |
|---|---:|
| 有效前进指令 | `0.00 ~ 0.10 m/s` |
| 有效横移指令 | 当前视觉伺服为 `0.00 m/s`，接口仍保留完整 `vy` |
| 有效角速度 | `-0.35 ~ +0.35 rad/s` |
| 当前真机安全上限 | `|vx|≤0.10, vy=0, |wz|≤0.35` |
| 感知推理中位耗时 | 约 `25 ms` |
| RGB-D 网络更新 | 当前约 `2.5~5 Hz`，命令包 watchdog 为 `1.2 s` |

当前导航不会主动后退；以后若避障/局部规划产生负 `vx` 或非零 `vy`，必须先确认 policy
训练范围和真机安全范围再开放，不能静默丢弃某一轴。

## 7. 运控侧建议的最小抽象

传输方式确定后，适配器至少需要这三个操作：

```python
class LocomotionBackend:
    def send_velocity(self, vx_mps: float, vy_mps: float, wz_rps: float) -> None:
        """更新最新的本体速度期望。"""

    def stop(self, reason: str) -> None:
        """锁存停止并使真机动作安全归零。"""

    def status(self) -> dict[str, object]:
        """返回 ready/running/stopped/fault、最后命令时间和故障原因。"""
```

集成层的调用规则：

```python
if supervised.stop_requested:
    backend.stop(supervised.stop_reason or "unspecified_stop")
else:
    cmd = supervised.command
    backend.send_velocity(cmd.forward_mps, cmd.lateral_mps, cmd.yaw_rate_rps)
```

这只是语义约定。若师兄已有等价 API，应编写薄适配器调用现有 API，不要求按上述类名重构。

## 8. 请师兄确认的事项

在编写真实 `CommandSink` 前，需要师兄回复：

1. 真机控制脚本的入口文件、启动命令和 Python 环境；
2. 接收命令的函数/类/队列/ROS 2 topic，以及是否必须同进程运行；
3. policy 输入是物理速度还是归一化值，三轴顺序、符号、比例和截断范围；
4. 当前最新 checkpoint 的路径及其对应训练配置；
5. policy 和底层发送循环频率，以及允许的上层命令更新频率；
6. 停止应调用哪个接口，零速度是否足够，是否另有 `STOPMOVE`/模式切换；
7. 运控侧 watchdog 阈值和故障状态的读取方式；
8. 是否提供实测本体速度、IMU yaw rate 或里程计作为跟踪反馈；
9. policy 是否完整支持 `vx / vy / wz` 同时输入；若有限制，请明确支持矩阵，不能由集成侧猜测；
10. 真机首次低速测试的建议上限和急停流程。

## 9. 给师兄的简短对接消息

> 我这边已用机载 D435i 完成无地图视觉接近真机闭环，已覆盖搜索、左右对准、接近、近场
> 居中、重捕获和安全停止。当前可提供经过安全监督的本体速度 `[vx, vy, wz]`（SI 单位），并同时提供
> `stop_requested/stop_reason`、导航状态、目标信息和单调时钟时间戳。请提供你重构后的真机
> 控制脚本入口，以及 policy 输入三轴的顺序、正方向、物理量/归一化比例、范围、循环频率
> 和停止接口；我会在集成层写薄适配器，不改你的 policy 内部实现。

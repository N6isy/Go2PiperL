# 腕部 RGB-D 一帧错位修复记录（2026-09-14）

## 现象

完整流程能够到达 `FINETUNE_GRASP`，但不执行下降抓取，随后返回 STOWED：

```text
received color=6 depth=5 within 5.0 s;
closest stamp delta=167.0 ms, required <= 50.0 ms
```

相机以 6 Hz 运行，单帧周期为 `1 / 6 = 166.7 ms`。因此 167 ms 不是普通网络抖动，
而是彩色帧与对齐深度帧错开了一整个采集周期。

## 原因

`real_preflight.launch.py` 和 `real_system.launch.py` 原先只设置了：

```text
align_depth.enable=true
```

该参数只负责把深度像素投影到彩色相机坐标系，不负责彩色与深度的时间同步。
驱动的 `enable_sync` 仍使用默认值 `false`。在 Go2 USB2 上行、640x480@6 Hz 条件下，
两路消息可能稳定错开一帧。

## 第一次修改与硬件验证结果

曾在预检和正式控制栈的 RealSense 启动参数中尝试：

```text
enable_sync=true
```

无运动预检确认运行参数为 `Sync Mode: On`，但当前两台 D435I 共用 Go2 USB2 上行时出现
`Depth stream start failure`，并且 IMU 采样为 0。因此该尝试已撤销，不能作为最终修复。

撤销后使用 USB 驱动解绑/重绑仍未恢复 Motion Module，说明相机已经进入需要断电重新枚举的
设备状态。此时必须物理拔插腕部相机（序列号 `233622079350`），不能绕过重力预检继续启动
控制器。前视相机序列号为 `243222071711`，不要误拔。

## 最终修改

驱动显式保持 `enable_sync=false`，检测端仍优先使用 50 ms 严格时间戳配对。只有在机械臂已停止
的感知服务调用期间，连续至少两组帧同时满足以下条件时，才启用固定相位配对：

- RGB 和深度回调到达间隔不超过 100 ms；
- 传感器时间戳差不超过 200 ms；
- 连续两组时间戳偏移方向相同；
- 连续偏移量变化不超过 25 ms。

这会接受实测约 167 ms 的稳定一帧相位差，但拒绝单帧偶发错位、方向变化、到达时间过远或
相位不稳定的数据。成功使用时日志会输出 `Using verified stationary RGB-D phase pairing`。

部署时还保留并同步了板端已有的独立彩色/深度尺寸校验参数
`expected_color_width/height` 与 `expected_depth_width/height`。否则单包重建后深度尺寸会回落到
节点默认的 `1280x720`，与本机 USB2 配置 `640x480` 不一致，导致无运动预检拒绝启动控制器。

仍保留检测端 `sync_tolerance_s=0.05`，没有把主门限整体放宽到 167~200 ms。

## 预期结果

重启 D1 栈后，正常帧继续走严格配对；若设备维持约 167 ms 固定相位，检测端约两个帧周期内
完成验证并返回 RGB-D 对。FINETUNE 不再等待 5 秒后以同步超时报错。

## 验证边界

本修改只改变相机帧同步，不改变观察姿态、抓取目标、MoveIt 轨迹、纠偏增益、安全棱柱或
碰撞模型。真机重启前仍需确认 Go2 趴稳、机械臂 STOWED、夹爪为空、工作区清空且急停可用。

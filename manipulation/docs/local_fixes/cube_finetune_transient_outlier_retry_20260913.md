# 立方体 FINETUNE 首组深度离群点修复（2026-09-13）

## 真机现象

Go2 完成 `0.20 m` 前进、左转约 `90°`、右移 `0.12 m` 并趴下后，D1 自动抓取已通过
Fast DDS 正常接受。机械臂成功完成观察、分类、策略规划和 `MOVE_PREGRASP`，在
`FINETUNE_GRASP` 安全门禁停止：

```text
closing_std=5.4 mm finger_std=0.3 mm
cube top centre is unstable across 3 frames
```

系统没有下降或闭爪，并通过碰撞检查返回 canonical STOWED。Go2 保持趴下并锁停。

## 根因证据

腕部 RGB 和 aligned depth 在 D1 容器内均稳定约 `6 Hz`，没有断流。首组三次立方体中心
估计的相关坐标为：

```text
frame 1: y=-0.335 m
frame 2: y=-0.322 m
frame 3: y=-0.322 m
```

第一帧相对后两帧偏约 `13 mm`，而后两帧几乎一致。这符合单次深度/分割离群点，不符合
持续的机身或物体晃动。原实现对首组三帧立即计算普通标准差，任何一个离群点都会直接结束
任务。

## 修复

- 保持原有 `2 mm` 最大标准差安全门槛，不放宽下降条件；
- 首个完整三帧集合不稳定时，等待 `1.0 s`；
- 重新采集一整套新的三帧，不能复用首组中的“好帧”；
- 第二组必须同时满足 closing/finger 两轴标准差不大于 `2 mm`；
- 第二组仍不稳定时继续返回 `FAILURE_REPOSITION_REQUIRED`，不下降、不闭爪；
- 将联合网关抓取结果超时从 `180 s` 增加到 `300 s`，容纳一次保守的完整重采样。

参数位于 `src/d1_manipulation/config/observe_target.yaml`：

```yaml
cube_finetune_stability_retries: 1
cube_finetune_stability_retry_settle_s: 1.0
```

## 验证

- 本机 AMD64 D1 Docker 镜像中重新编译 `d1_manipulation` 成功；
- `colcon test --packages-select d1_manipulation`：54 项测试通过，0 失败；
- 保留原始碰撞、IK、深度验证和 2 mm 精调稳定性门禁。

## Go2 板端部署

- 板端原文件备份：
  `/home/lzq/Project/Go2_Codebase/.codex_deploy_backups/20260913_151757`；
- 三个立方体精调文件经 SHA-256 核对后同步；
- 测试发现板端 `drop_object_server.cpp` 仍为会在 goal 回调中等待状态服务的旧版，已先备份
  再同步本地既有的 Action goal-response 修复；
- Go2 ARM64 构建成功，板端现有测试集合 53 项全部通过；
- 第一次启动时 D435i RGB/深度正常但 IMU 为 `0/200`；软件重启两次结果相同，没有绕过
  gravity 门禁；
- 物理重插腕部相机 `233622079350` 后，预检的网络、关节、相机和 gravity 全部通过；
- 运行节点确认参数 `cube_finetune_stability_retries=1`、
  `cube_finetune_stability_retry_settle_s=1.0`；
- 最终状态为 `READY_STOWED/PAYLOAD_EMPTY/POSE_STOWED`，RGB 和 aligned depth 约 `6 Hz`，
  `/arm/tasks/pick_object` Action server 在线。

本修复只处理“首组三帧受单次离群点污染”。它不会让不稳定目标通过，也不能替代真机低速
复测。

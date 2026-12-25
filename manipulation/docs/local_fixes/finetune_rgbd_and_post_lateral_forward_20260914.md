# FINETUNE RGB-D 抖动与横移后前进修正（2026-09-14）

## 现场现象

黄色立方体抓取已通过观察、分类、粗/细位姿估计和预抓取运动，进入 `FINETUNE_GRASP` 后
失败：

```text
fresh synchronized wrist RGB-D frame is unavailable
```

动作按设计安全恢复到 `READY_STOWED / PAYLOAD_EMPTY / POSE_STOWED`。

## 诊断证据

失败后只读检测显示腕部相机没有完全掉线：RGB 约 `4.5 Hz`，aligned depth 约 `2.45 Hz`，
深度最大帧间隔接近 `0.97 s`。精调会连续获取三组新鲜 RGB-D；此前每组仅等待 3 秒，且
时间戳差必须不超过 20 ms，其中任意一组在 USB/CPU 抖动时配对失败就会终止整次抓取。

## 修正

- 新鲜同步帧等待：`3.0 s -> 5.0 s`；
- 同步时间戳容差：`20 ms -> 50 ms`；
- 超时诊断增加窗口内 RGB 数量、深度数量、最接近时间戳差和要求值；
- 机械臂仅在停止的观察/精调阶段使用这组帧，目标类别、深度验证、稳定性、碰撞与抓取
  门禁均未放宽。

根据现场要求，Go2 横移 `0.17 m` 后新增沿新机身正前方移动 `0.10 m`：速度 `0.05 m/s`，
使用里程计闭环，横向漂移上限 `0.04 m`、航向漂移上限 `5°`、超时 `5 s`。运动全过程
要求新鲜 LiDAR，并计算矩形 footprint 的直线平移扫掠；余量低于既有紧急阈值即锁停。

## 离线验证

- integration 单元测试：32 项通过；
- D1 配置测试：16 项通过；
- Shell 语法、Python 编译和 `git diff --check` 通过；
- 未向真机发送运动命令。

## 板端部署结果

安全确认后已部署并重启。原文件备份：

```text
/home/lzq/Project/Go2_Codebase/.codex_deploy_backups/20260914_finetune_rgbd_before
```

第一次同步整份开发机感知脚本时，发现板端 `d1_perception_adapter` 版本较旧，缺少开发机
脚本所需的 `fit_bowl_circle_on_plane` 导出，感知节点以 `ImportError` 退出。该不完整控制栈已
立即停止，随后以板端备份脚本为基线，仅应用本次 RGB-D 等待、同步容差和诊断补丁，避免把
无关的碗估计升级混入本次部署。

最终结果：

- 板端构建成功，55 项 D1 测试通过；
- `d1_detect_target` 正常启动，完整栈输出 `D1 REAL CONTROL STACK READY`；
- `fresh_frame_timeout_s = 5.0`；
- `sync_tolerance_s = 0.05`；
- `target_detection_timeout_s = 30.0`；
- `perception_estimation_timeout_s = 30.0`；
- 腕部 RGB 约 `5.04 Hz`，aligned depth 约 `5.81 Hz`；
- 最终状态 `READY_STOWED / PAYLOAD_EMPTY / POSE_STOWED`，`failure_code` 为空。

最终启动日志：

```text
/home/lzq/Project/Go2_Codebase/manipulation/log/runtime/codex_restart_20260914_finetune_rgbd_v2.log
```

开发机 T5 必须停止旧进程并重新启动，才会加载新增 0.10 m 阶段。

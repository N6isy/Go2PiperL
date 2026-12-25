# 黄色立方体精调自适应采样（2026-09-14）

## 现场问题

联合真机流程进入 `FINETUNE_GRASP` 后耗时约 236.6 秒。当前 Orin 上一次立方体估计约需
12～14 秒；原流程每轮固定取 3 帧，最多 6 轮，共执行 18 次完整视觉推理。

本次六轮的 closing 方向安全区外误差依次为：

```text
13.86, 7.61, 7.48, 2.84, 3.09, 7.51 mm
```

系统没有卡死，而是在完成固定三帧采样。5 次修正后仍未进入标定安全棱柱，因此按设计
禁止下降，并恢复 STOWED。

## 版本核对

- 开发机与 Go2 板端 Git HEAD 均为 `f982533e6302b07f6b81efabde91f44dd4d0c8ef`；
- 两端 `yellow_cube_pick_strategy.cpp` 和 `observe_target.yaml` 的 SHA-256 完全相同；
- 与此前保留的 `unitree_arm_git` 比较，精调坐标轴、安全边界、增益 0.4、单步 8 mm、
  累计 20 mm 均未改变；
- 当前版本改变了观察候选优先顺序，并增加感知超时和瞬时离群重采，但没有改变黄色立方体
  的标定安全区与修正公式。
- 板端 `detect_target_server.py` 与开发机脚本的全文件差异只涉及碗的圆拟合；黄色立方体的
  取帧、顶面深度过滤、轮廓投影、正方形拟合以及 COARSE/FINE/FINETUNE 返回逻辑一致。

因此没有发现“板端混用错误版本”或“标定参数被新版覆盖”的证据。联合流程与单机械臂
测试的主要差异是 Go2 转身、横移、前进、趴下后形成的实际物体相对位姿，以及当前 Orin
使用 CPU 视觉推理。

## 修改内容

只修改黄色立方体精调采样策略：

1. 先获取 `cube_finetune_quick_samples=1` 帧；
2. 若单帧估计仍在安全棱柱外，直接计算原有的有界修正，不额外获取三帧；
3. 单帧估计首次进入安全棱柱后，重新获取原有完整 3 帧；
4. 只有完整 3 帧的均值位于安全区内、且标准差不超过原有 2 mm 门槛，才允许下降；
5. 完整确认不稳定时，仍保留原有一次三帧重采。

未修改安全边界、修正增益、单步/累计位移上限、最大修正次数、运动速度、碰撞检查或
下降门禁。最坏的安全区外失败路径由 18 次推理减少到 6 次；成功路径通常为若干次单帧
修正加一次三帧确认。

## 部署状态

已在操作员确认 Go2 趴稳、机械臂 STOWED 且托稳、夹爪为空、T5/T6 停止、工作区清空和
急停可用后部署。旧文件备份位于：

```text
/home/lzq/Project/Go2_Codebase/.codex_deploy_backups/20260914_adaptive_sampling_before
```

第一次 ARM64 构建被 Conda 的 `libssl.so.3` 污染，链接器同时使用系统 OpenSSL 3.0 与
`/opt/conda/lib` 中更新版本的 OpenSSL，产生 `OPENSSL_3.2/3.6` 未定义符号。该构建没有
启动控制栈。随后明确使用 `/usr/bin/python3`、系统 fmt 和系统 OpenSSL，清理 CMake 缓存后
重新构建成功。

板端结果：

- ARM64 `d1_manipulation` 构建成功；
- 48 项板端测试，0 错误、0 失败；
- 无运动预检网络、机械臂反馈/限位、腕部 RGB-D 和重力全部 PASS；
- 运行参数为 `cube_finetune_adaptive_sampling=true`、
  `cube_finetune_quick_samples=1`、`cube_finetune_samples=3`；
- 最终状态 `READY_STOWED / PAYLOAD_EMPTY / STOWED`，未发送抓取 Goal。

运行精调后，日志应出现：

```text
Cube FINETUNE_GRASP adaptive quick observation: 1 frame(s), outside=... mm
```

开发机独立构建通过；`d1_manipulation` 共 49 项测试，0 错误、0 失败。板端比开发机少 1 项
测试，是因为板端为兼容现有 `d1_perception_adapter` 保留了不含新版碗圆拟合测试的感知脚本；
黄色立方体路径一致。

板端启动日志：

```text
/home/lzq/Project/Go2_Codebase/manipulation/log/runtime/codex_restart_20260914_adaptive_sampling.log
```

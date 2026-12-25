# 真机 CLASSIFY_TARGET 超时与动态坐标交接修正（2026-09-13）

## 现场现象

完整联合流程成功完成目标跟随、前进 0.203 m、左转 89.5°、横移 0.121 m、趴下和
D1 `PLAN_OBSERVE`，随后在 `CLASSIFY_TARGET` 失败：

```text
target detection timed out; arm recovered to canonical STOWED
```

网关随后以 `arm_pick_finished_without_payload` 锁停。机械臂最终状态经只读检查确认为
`READY_STOWED / PAYLOAD_EMPTY`，不是执行碰撞或 FAULTED。

## 根因证据

1. 板端腕部彩色和 aligned depth 仍连续发布，实测约 3.4～4.5 Hz；
2. 在机械臂不运动时单独调用 `/arm/perception/detect_target`，一次请求耗时约 11.44 s；
3. `pick_object_server.cpp` 原先把等待时间写死为 15 s；动作后相机稳定、首次推理或系统
   竞争只需多消耗数秒，C++ 调用方便会先放弃仍在执行的检测请求；
4. 前端日志本来已保存 `position_camera_m` 和 `position_body_m`，但 UDP 控制包没有把活动
   目标三维点交给网关，因此双相机标定没有真正参与自动 Pick 的运行时提示点。

最近一次完整真机日志给出了更直接的时间证据：进入 `CLASSIFY_TARGET` 的时间戳为
`1789298440.460`，检测器打印 `Matched yellow_cube` 的时间戳为 `1789298455.875`，相差约
`15.415 s`。调用方在结果到达前约 0.02 s 已经触发超时和 STOWED 恢复，因此日志顺序看起来
像“失败后又识别成功”。

## 修改

- `target_detection_timeout_s` 参数化并设为 30 s；检测服务仍保留自己的 3 s 新鲜同步帧
  超时和全部置信度/深度门禁；
- UDP 增加 `active_target_position_body_m`；
- 网关在目标锁定时把狗头 RGB-D 点转换并冻结到 `odom`，运动结束后再换回当前机身坐标；
- 动态侧向提示必须处于 0.25～0.55 m、与选定左右侧一致，且前后偏差不超过 0.20 m；
  否则回退固定 `±0.35 m`；
- 保留操作者确认的靠近策略：左转后目标在右侧时向右横移，右转后目标在左侧时向左横移；
- 日志增加 `seed_source`，可直接判断本次使用动态点还是固定回退。

动态点只是 D1 的粗略观察提示。腕部相机仍须重新识别目标，MoveIt 仍须完成规划，所有
FINETUNE、碰撞、关节反馈和载荷验证门禁均未放宽。

## 离线验证

- `integration`：30/30 通过；
- `navigation`：14/14 通过；
- D1 AMD64 容器：编译成功，7 个 CTest 目标全部通过；
- 隔离 `ROS_DOMAIN_ID=99` 假 Action 回放：前进、左转、向右靠近横移、趴下、单次 Pick、
  CARRY 确认和站立契约通过；未连接真机控制域。

## 性能现状与本次修复边界

板端运行中的检测进程使用 Conda PyTorch `2.13.0`，现场检查为
`torch.cuda.is_available() == False`，当前检测实际走 CPU。Go2 Orin 为 JetPack 5 / L4T R35
一代环境，而现有容器以普通 `runc` 启动，直接替换 PyTorch 或强行启用 GPU 会同时涉及
NVIDIA 容器运行时、CUDA ABI 和 Python 版本兼容，不适合作为本轮真机验收中的临时改动。

因此本轮采用 30 秒上限解决“CPU 推理已成功但 15 秒误判超时”的确定性问题，不降低检测
置信度、深度验证或碰撞门禁。GPU/TensorRT 加速应作为独立优化阶段，在不控制真机的镜像中
完成兼容性验证和推理一致性对比后再部署。

## 第二个同类等待点：ESTIMATE_POSE

第一次部署 `target_detection_timeout_s=30.0` 后，完整联合真机流程已经越过
`CLASSIFY_TARGET`，但在 `ESTIMATE_POSE` 再次失败。现场日志证明估计器实际上成功输出：

```text
candidate class=yellow_cube confidence=0.960 accepted=True status=depth_verified
Cube coarse estimate: center=(0.143, -0.357, -0.100)
PICK FAILED: failed_state=ESTIMATE_POSE detail=cube coarse estimation unavailable
```

原因是 `yellow_cube_pick_strategy.cpp` 的 COARSE/FINE/FINETUNE 服务调用仍单独写死
`future.wait_for(15s)`。分类等待参数不会影响这个策略内部等待，所以粗估计结果到达边界时，
策略已经返回失败。

修正方式：

- 增加统一参数 `perception_estimation_timeout_s: 30.0`；
- 立方体、西葫芦和碗三个策略的 COARSE/FINE/FINETUNE 全部使用该参数；
- 删除三个策略中残留的写死 `future.wait_for(15s)`；
- 超时时明确报告物体类别、估计阶段和等待秒数，不再笼统显示 `estimation unavailable`；
- 不修改置信度、深度、稳定性、碰撞或运动安全门禁。

开发机源码测试 17 项通过，AMD64 C++ 编译通过。部署后必须同时检查：

```bash
ros2 param get /d1_pick_object target_detection_timeout_s
ros2 param get /d1_pick_object perception_estimation_timeout_s
```

两项都应返回 `Double value is: 30.0`。

第二层修复经操作员授权后已同步到 Go2 Orin。同步前备份位于：

```text
/home/lzq/Project/Go2_Codebase/.codex_deploy_backups/20260913_estimate_timeout_before
```

板端 ARM64 重新编译成功，`d1_manipulation` 的 7 个 CTest 目标、共 54 项测试全部通过，
0 错误、0 失败、0 跳过。编译仅出现 MoveIt `computeCartesianPath` 旧接口的既有弃用警告，
与本次超时修复无关。

## 部署结果

操作员完成安全确认后，2026-09-13 已将三份最小修复文件同步到 Go2 Orin：

- `src/d1_manipulation/src/pick_object_server.cpp`；
- `src/d1_manipulation/config/observe_target.yaml`；
- `src/d1_manipulation/test/test_gripper_profiles.py`。

同步前板端原文件备份位于：

```text
/home/lzq/Project/Go2_Codebase/.codex_deploy_backups/20260913_classify_timeout_before
```

同步后开发机与板端三个文件的 SHA-256 完全一致。ARM64 原生编译成功，板端
`d1_manipulation` 的 7 个 CTest 目标、共 53 项测试全部通过。重新启动后的无运动验收结果：

```text
target_detection_timeout_s = 30.0
state = READY_STOWED
payload = PAYLOAD_EMPTY
canonical_pose = STOWED
failure_code = ''
wrist color ~= 5.67 Hz
wrist aligned depth ~= 5.60 Hz
```

控制栈启动日志保存在：

```text
/home/lzq/Project/Go2_Codebase/manipulation/log/runtime/codex_restart_20260913_30s.log
```

首次真机复测仍应观察 `seed_source`、`Front RGB-D target after staging`、横移方向和
`CLASSIFY_TARGET` 耗时，不得无人值守运行。30 秒修改只消除已确认的等待竞态，不保证目标
摆放、光照、腕部视野或后续精定位一定成功；这些门禁会继续按原设计安全失败。

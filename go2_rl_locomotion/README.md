# `go2_rl_locomotion` — Unitree Go2 EDU + 背负 PiPER-L 底层 RL 运控工程（Phase 1 → Phase 2）

本目录为独立自包含新工程，**零修改**仓库内 `./integration/`、`./locomotion/`、`./manipulation/` 及 3 个标定哈希锁文件。

## 架构要点
- **单网络双阶段（维度锁死 265 维）**：单帧 53 维（`omega[3], g_proj[3], cmd[5], q_rel[12], dq[12], prev_act[12], q_arm[6]`）× 5 帧历史（`oldest_to_newest`）→ 12 维腿关节目标偏移 `q_des = q_def + scale * a_t`。
- **完整多刚体复合模型**：同源生成 `assets/urdf/go2_piper_composite.urdf`（Isaac Lab）与 `assets/mjcf/go2_piper_composite.xml`（`unitree_mujoco`），保留 Go2 12 腿 + 安装板/Orin坞/供电盒/前相机 + 6 轴 PiPER-L + AGX 夹爪 + 腕相机真实垂直高度与惯量张量，并自动配平至秤测 `(M_total, x_CoM, y_CoM)` 误差 `< 0.5 mm`。

## 常用命令流
1. **更新实测标定表并重建复合 URDF/MJCF**：
   ```bash
   # 编辑 configs/physical_calibration.yaml 填入秤测与卷尺数据，并将 operator_verified 改为 true
   python3 scripts/build_and_verify_composite.py --require-operator-verified
   ```
2. **启动 Gate 1 训练（conda `isaaclab` 环境）**：
   ```bash
   conda activate isaaclab
   python scripts/train_isaaclab.py --phase 1 --num_envs 1024 --max_iterations 2000 --headless
   ```
3. **导出 `policy.onnx` + `deploy.yaml` 并跑 `unitree_mujoco` Gate 1 门禁**：
   ```bash
   python scripts/export_policy_deploy.py --checkpoint <model_xxx.pt> --output-dir exported/phase1
   python scripts/eval_mujoco_gate1.py --onnx exported/phase1/policy.onnx --deploy-yaml exported/phase1/deploy.yaml
   ```
4. **运行全量离线单元测试**：
   ```bash
   /usr/bin/python3 -m unittest discover -s tests -v
   ```

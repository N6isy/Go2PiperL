#!/usr/bin/env python3
"""先序工程全量离线单元测试套件（纯 CPU，可在标准沙箱中秒级跑通）。"""

from __future__ import annotations

import math
from pathlib import Path
import tempfile
import unittest

import numpy as np
import yaml

PKG_ROOT = Path(__file__).resolve().parents[1]
import sys
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

from go2_rl_lab.calibration import (
    compute_go2_foot_positions_in_base,
    quat_wxyz_to_rotmat,
    rotmat_to_quat_wxyz,
    rpy_to_rotmat,
    solve_com_from_weighing,
)
from go2_rl_lab.composite_builder import build_and_verify_composite_assets
from go2_rl_lab.contract import (
    ACTION_DIM,
    DEFAULT_LEG_Q_12,
    HISTORY_LEN,
    LEG_JOINT_NAMES,
    ObservationHistoryBuffer,
    SINGLE_OBS_DIM,
    STOWED_ARM_Q_RAD,
    TOTAL_ACTOR_OBS_DIM,
    build_joint_permutation,
    build_single_frame_obs_53,
    make_deploy_yaml_dict,
    projected_gravity_from_quat_wxyz,
    raw_action_to_joint_targets,
)


class TestGo2RlPreworkContracts(unittest.TestCase):
    def test_rotation_roundtrip(self) -> None:
        for rpy in [(0.0, 0.0, 0.0), (0.3, -0.4, 1.2), (1.5707963, -0.1357866, -3.1415926)]:
            R = rpy_to_rotmat(*rpy)
            q = rotmat_to_quat_wxyz(R)
            R2 = quat_wxyz_to_rotmat(q)
            np.testing.assert_allclose(R, R2, atol=1e-9)

    def test_projected_gravity(self) -> None:
        g_flat = projected_gravity_from_quat_wxyz([1.0, 0.0, 0.0, 0.0])
        np.testing.assert_allclose(g_flat, [0.0, 0.0, -1.0], atol=1e-6)
        # 绕 Y 轴正转 +30°（低头 pitch > 0）：重力在 +X 投影应为 +sin(30°)=+0.5
        q_pitch = rotmat_to_quat_wxyz(rpy_to_rotmat(0.0, math.radians(30.0), 0.0))
        g_pitch = projected_gravity_from_quat_wxyz(q_pitch)
        self.assertAlmostEqual(float(g_pitch[0]), 0.5, places=5)
        self.assertAlmostEqual(float(g_pitch[1]), 0.0, places=5)
        self.assertAlmostEqual(float(g_pitch[2]), -math.cos(math.radians(30.0)), places=5)

    def test_obs_53x5_and_joint_permutation(self) -> None:
        # 模拟 Isaac 广度优先关节序 (FL, FR, RL, RR) 到 SDK 序 (FR, FL, RR, RL) 的映射
        isaac_order = [
            "FL_hip_joint", "FR_hip_joint", "RL_hip_joint", "RR_hip_joint",
            "FL_thigh_joint", "FR_thigh_joint", "RL_thigh_joint", "RR_thigh_joint",
            "FL_calf_joint", "FR_calf_joint", "RL_calf_joint", "RR_calf_joint",
        ]
        perm = build_joint_permutation(isaac_order, LEG_JOINT_NAMES)
        reordered = tuple(isaac_order[i] for i in perm)
        self.assertEqual(reordered, LEG_JOINT_NAMES)

        buf = ObservationHistoryBuffer()
        f0 = build_single_frame_obs_53(
            base_ang_vel_body=[0.1, -0.2, 0.3],
            projected_gravity_body=[0.0, 0.0, -1.0],
            command_5d_raw=[0.5, 0.0, 0.2, 0.25, 0.22],  # Phase 1 必须锁死 pitch/height
            q_leg_sdk12=DEFAULT_LEG_Q_12,
            dq_leg_sdk12=[0.0] * 12,
            prev_raw_action_sdk12=[0.0] * 12,
            q_arm_6=[0.9, 0.9, 0.9, 0.9, 0.9, 0.9],      # Phase 1 必须忽略外部传入，固定贴背角
            phase1_lock=True,
        )
        self.assertEqual(f0.shape, (SINGLE_OBS_DIM,))
        self.assertAlmostEqual(float(f0[9]), 0.0, places=6)   # locked pitch
        self.assertAlmostEqual(float(f0[10]), 0.0, places=6)  # locked height - h_nom
        np.testing.assert_allclose(f0[47:53], STOWED_ARM_Q_RAD, atol=1e-6)

        stacked = buf.reset(f0)
        self.assertEqual(stacked.shape, (TOTAL_ACTOR_OBS_DIM,))
        self.assertEqual(TOTAL_ACTOR_OBS_DIM, 275)

        f1 = f0.copy()
        f1[0] = 0.99
        stacked1 = buf.push(f1)
        # oldest_to_newest: 最新帧在末尾 [-55:]
        self.assertAlmostEqual(float(stacked1[-SINGLE_OBS_DIM]), 0.99, places=5)
        self.assertAlmostEqual(float(stacked1[0]), float(f0[0]), places=5)

    def test_action_slew_and_safety_clamp(self) -> None:
        clipped, q_des = raw_action_to_joint_targets([10.0] * ACTION_DIM, prev_q_des_12=DEFAULT_LEG_Q_12, max_step_rad=0.2)
        self.assertTrue(np.all(np.abs(clipped) <= 6.0))
        self.assertTrue(np.all(np.abs(q_des - np.asarray(DEFAULT_LEG_Q_12)) <= 0.2001))

    def test_weighing_fk_and_com_inversion(self) -> None:
        feet = compute_go2_foot_positions_in_base(DEFAULT_LEG_Q_12)
        self.assertGreater(feet["FR"][0], 0.10)
        self.assertLess(feet["RR"][0], -0.15)
        self.assertGreater(feet["FL"][1], 0.10)
        self.assertLess(feet["FR"][1], -0.10)

        cfg = yaml.safe_load((PKG_ROOT / "configs/physical_calibration.yaml").read_text(encoding="utf-8"))
        # 构造一个已知横向偏左 15 mm 的合成秤测用例，校验反算精度
        W_m = 0.300
        cfg["measured_weighing"]["total_mass_kg"] = 22.0
        cfg["measured_weighing"]["front_legs_kg"] = 10.0
        cfg["measured_weighing"]["rear_legs_kg"] = 12.0
        cfg["measured_weighing"]["left_legs_kg"] = 12.1  # (12.1/22 - 0.5) * 0.300 = +0.015 m
        cfg["measured_weighing"]["right_legs_kg"] = 9.9
        cfg["measured_weighing"]["track_width_W_mm"] = 300.0
        res = solve_com_from_weighing(cfg)
        self.assertAlmostEqual(res.y_com_m, 0.015, places=6)
        self.assertAlmostEqual(res.front_rear_sum_error_kg, 0.0, places=6)

    def test_composite_urdf_and_mjcf_builder_precision(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            manifest = build_and_verify_composite_assets(output_dir=Path(tmp))
            self.assertTrue(manifest["cross_check"]["passed"])
            self.assertLess(manifest["cross_check"]["max_com_xy_error_mm"], 0.5)
            self.assertLess(manifest["cross_check"]["max_mass_error_kg"], 1e-4)

    def test_deploy_yaml_contract(self) -> None:
        d1 = make_deploy_yaml_dict(phase=1)
        d2 = make_deploy_yaml_dict(phase=2)
        self.assertEqual(d1["dimensions"]["actor_input_dim"], 275)
        self.assertEqual(d2["dimensions"]["actor_input_dim"], 275)
        self.assertTrue(d1["phase_switches"]["lock_pitch_and_height"])
        self.assertFalse(d1["phase_switches"]["enable_can_arm_reader"])
        self.assertFalse(d2["phase_switches"]["lock_pitch_and_height"])
        self.assertTrue(d2["phase_switches"]["enable_can_arm_reader"])

    def test_lr_symmetry_involution(self) -> None:
        import torch
        from tensordict import TensorDict
        from go2_rl_lab.isaac_task.symmetry import (
            compute_symmetric_states,
            flip_act_12_lr,
            flip_critic_priv_32_lr,
            flip_obs_265_lr,
        )

        rng = torch.Generator().manual_seed(7)
        obs_p = torch.randn((4, TOTAL_ACTOR_OBS_DIM), generator=rng)
        obs_c = torch.cat([obs_p, torch.randn((4, 32), generator=rng)], dim=-1)
        act = torch.randn((4, ACTION_DIM), generator=rng)

        # 对合性检验：两次左右镜像必须精准还原
        torch.testing.assert_close(flip_obs_265_lr(flip_obs_265_lr(obs_p)), obs_p)
        torch.testing.assert_close(flip_act_12_lr(flip_act_12_lr(act)), act)
        torch.testing.assert_close(
            flip_critic_priv_32_lr(flip_critic_priv_32_lr(obs_c[:, TOTAL_ACTOR_OBS_DIM:])),
            obs_c[:, TOTAL_ACTOR_OBS_DIM:],
        )

        # 站立零速零角速度基准帧在左右镜像下应严格保持不变
        f_def = torch.from_numpy(
            build_single_frame_obs_53(
                base_ang_vel_body=[0.0, 0.0, 0.0],
                projected_gravity_body=[0.0, 0.0, -1.0],
                command_5d_raw=[0.5, 0.0, 0.0, 0.0, 0.30],
                q_leg_sdk12=DEFAULT_LEG_Q_12,
                dq_leg_sdk12=[0.0] * 12,
                prev_raw_action_sdk12=[0.0] * 12,
                q_arm_6=STOWED_ARM_Q_RAD,
                phase1_lock=True,
                gait_phase_01=0.0,
            )
        )
        # 零时钟相位(0,0)在镜像下不变；行走非零相位(sin,cos)在镜像下应精确取反(-sin,-cos)
        f_zero_clk = f_def.clone()
        f_zero_clk[53:55] = 0.0
        torch.testing.assert_close(flip_obs_265_lr(f_zero_clk.repeat(1, HISTORY_LEN)), f_zero_clk.repeat(1, HISTORY_LEN))
        f_walk = f_def.clone()
        f_walk[53] = 0.6
        f_walk[54] = 0.8
        flipped_walk = flip_obs_265_lr(f_walk.repeat(1, HISTORY_LEN))
        torch.testing.assert_close(flipped_walk[0, 53:55], torch.tensor([-0.6, -0.8]))

        td = TensorDict({"policy": obs_p, "critic": obs_c}, batch_size=[4])
        obs_aug, act_aug = compute_symmetric_states(None, obs=td, actions=act)
        self.assertEqual(obs_aug.batch_size[0], 8)
        self.assertEqual(act_aug.shape, (8, ACTION_DIM))
        _, act_only = compute_symmetric_states(None, obs=None, actions=act)
        self.assertEqual(act_only.shape, (8, ACTION_DIM))


if __name__ == "__main__":
    unittest.main(verbosity=2)

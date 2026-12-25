#!/usr/bin/env python3
"""Gate 1 unitree_mujoco Sim-to-Sim 自动化闭环门禁评测器。

严格验证 Gate 1 四大硬验收指标：
1. 零速静站 10s：水平前溜 < 1.0 cm (0.01 m)，且无原地踏步（四足持续稳定触地）；
2. 前进直行（vx=+0.40 m/s, 6s）：单位距离偏航 < 2.0 deg/m；
3. 后退直行（vx=-0.30 m/s, 6s）：单位距离偏航 < 2.0 deg/m；
4. 后髋稳态力矩、四腿力矩均衡比、动作平滑度 (Δa RMS) 统计与全过程防摔判定。

同时支持 `--zero-policy-smoke` 模式，在训练前先行验证复合 MJCF 加载、质量/质心与 PD 静站闭环。
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys
from typing import Any

import mujoco
import numpy as np
import yaml

PKG_ROOT = Path(__file__).resolve().parents[1]
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

from go2_rl_lab.contract import (
    ARM_JOINT_NAMES,
    DEFAULT_BASE_HEIGHT_M,
    DEFAULT_BODY_PITCH_RAD,
    DEFAULT_KD_12,
    DEFAULT_KP_12,
    DEFAULT_LEG_Q_12,
    LEG_JOINT_NAMES,
    ObservationHistoryBuffer,
    STOWED_ARM_Q_RAD,
    build_single_frame_obs_53,
    projected_gravity_from_quat_wxyz,
    raw_action_to_joint_targets,
)


def _yaw_from_quat_wxyz(quat: np.ndarray) -> float:
    w, x, y, z = [float(v) for v in quat]
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _wrap_angle(rad: float) -> float:
    return math.atan2(math.sin(rad), math.cos(rad))


class MuJoCoCompositeEvaluator:
    def __init__(self, scene_xml: Path, onnx_path: Path | None = None, deploy_yaml: Path | None = None) -> None:
        self.scene_xml = scene_xml
        self.model = mujoco.MjModel.from_xml_path(str(scene_xml))
        self.data = mujoco.MjData(self.model)
        self.model.opt.timestep = 0.002  # 500Hz 物理步，对齐板端 500Hz LowCmd 周期
        self.substeps_per_policy = 10    # 500Hz / 10 = 50Hz 策略步

        self.deploy_cfg = yaml.safe_load(deploy_yaml.read_text(encoding="utf-8")) if deploy_yaml else None
        self.kp = np.asarray(
            self.deploy_cfg["actuation"]["kp_12"] if self.deploy_cfg else DEFAULT_KP_12, dtype=np.float64
        )
        self.kd = np.asarray(
            self.deploy_cfg["actuation"]["kd_12"] if self.deploy_cfg else DEFAULT_KD_12, dtype=np.float64
        )
        self.q_def = np.asarray(
            self.deploy_cfg["joint_mapping"]["default_leg_q_rad"] if self.deploy_cfg else DEFAULT_LEG_Q_12,
            dtype=np.float64,
        )
        self.q_arm_stowed = np.asarray(
            self.deploy_cfg["joint_mapping"]["stowed_arm_q_rad"] if self.deploy_cfg else STOWED_ARM_Q_RAD,
            dtype=np.float64,
        )

        # 精确映射 SDK 顺序 (FR, FL, RR, RL) 的 qpos / qvel / actuator 索引
        self.leg_qpos_ids = [int(self.model.jnt_qposadr[mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, n)]) for n in LEG_JOINT_NAMES]
        self.leg_qvel_ids = [int(self.model.jnt_dofadr[mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, n)]) for n in LEG_JOINT_NAMES]
        self.leg_act_ids = [int(mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, n.removesuffix("_joint"))) for n in LEG_JOINT_NAMES]

        self.arm_qpos_ids = [int(self.model.jnt_qposadr[mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, n)]) for n in ARM_JOINT_NAMES]
        self.arm_act_ids = [int(mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, f"{n}_pos_act")) for n in ARM_JOINT_NAMES]
        self.foot_geom_ids = [int(mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, g)) for g in ("FR", "FL", "RR", "RL")]
        self.base_body_id = int(mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "base_link"))

        self.single_obs_dim = int(self.deploy_cfg.get("dimensions", {}).get("single_obs_dim", 53))
        self.gait_cfg = self.deploy_cfg.get("gait_clock", {})
        self.gait_clock_enabled = bool(self.gait_cfg.get("enabled", self.single_obs_dim >= 55))
        self.gait_freq_hz = float(self.gait_cfg.get("freq_hz", 2.0))
        self.gait_phase = 0.0

        self.session = None
        if onnx_path is not None:
            import onnxruntime as ort

            self.session = ort.InferenceSession(str(onnx_path), providers=["CPUExecutionProvider"])

    def reset_standing(self) -> tuple[ObservationHistoryBuffer, np.ndarray, np.ndarray]:
        mujoco.mj_resetData(self.model, self.data)
        self.data.qpos[0:3] = [0.0, 0.0, 0.34]
        self.data.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
        for idx, qv in zip(self.leg_qpos_ids, self.q_def):
            self.data.qpos[idx] = qv
        for idx, qa in zip(self.arm_qpos_ids, self.q_arm_stowed):
            self.data.qpos[idx] = qa
        self.data.qvel[:] = 0.0
        self.gait_phase = 0.0
        mujoco.mj_forward(self.model, self.data)

        # 用 0.4s PD 预稳落地
        for _ in range(200):
            self._apply_pd_and_step(self.q_def)

        hist = ObservationHistoryBuffer(single_dim=self.single_obs_dim)
        prev_act = np.zeros(12, dtype=np.float32)
        prev_q_des = self.q_def.astype(np.float32).copy()
        frame0 = self._read_obs_frame_53(0.0, 0.0, 0.0, prev_act)
        hist.reset(frame0)
        return hist, prev_act, prev_q_des

    def _apply_pd_and_step(self, q_des_sdk12: np.ndarray) -> None:
        q_cur = np.array([self.data.qpos[i] for i in self.leg_qpos_ids], dtype=np.float64)
        dq_cur = np.array([self.data.qvel[i] for i in self.leg_qvel_ids], dtype=np.float64)
        tau = self.kp * (q_des_sdk12 - q_cur) - self.kd * dq_cur
        for i, act_id in enumerate(self.leg_act_ids):
            lo, hi = self.model.actuator_ctrlrange[act_id]
            self.data.ctrl[act_id] = float(np.clip(tau[i], lo, hi))
        for act_id, qa in zip(self.arm_act_ids, self.q_arm_stowed):
            self.data.ctrl[act_id] = float(qa)
        mujoco.mj_step(self.model, self.data)

    def _read_obs_frame_53(self, vx: float, vy: float, wz: float, prev_act: np.ndarray) -> np.ndarray:
        quat = self.data.qpos[3:7]
        omega = self.data.qvel[3:6]  # MuJoCo freejoint 角速度在本体坐标系下
        g_proj = projected_gravity_from_quat_wxyz(quat)
        q_leg = np.array([self.data.qpos[i] for i in self.leg_qpos_ids], dtype=np.float32)
        dq_leg = np.array([self.data.qvel[i] for i in self.leg_qvel_ids], dtype=np.float32)
        is_moving = math.sqrt(vx * vx + vy * vy + wz * wz) >= 0.03
        if self.gait_clock_enabled and is_moving:
            self.gait_phase = (self.gait_phase + self.gait_freq_hz * 0.02) % 1.0
        frame_full = build_single_frame_obs_53(
            base_ang_vel_body=omega,
            projected_gravity_body=g_proj,
            command_5d_raw=(vx, vy, wz, DEFAULT_BODY_PITCH_RAD, DEFAULT_BASE_HEIGHT_M),
            q_leg_sdk12=q_leg,
            dq_leg_sdk12=dq_leg,
            prev_raw_action_sdk12=prev_act,
            q_arm_6=self.q_arm_stowed,
            phase1_lock=True,
            gait_phase_01=self.gait_phase,
        )
        # 兼容旧版 53 维策略 (v14/v15/v17) 与新版 55 维步态时钟策略 (v19+)
        return frame_full[: self.single_obs_dim].copy()

    def _count_feet_in_contact(self) -> int:
        touched = set()
        for i in range(self.data.ncon):
            c = self.data.contact[i]
            if c.geom1 in self.foot_geom_ids:
                touched.add(int(c.geom1))
            if c.geom2 in self.foot_geom_ids:
                touched.add(int(c.geom2))
        return len(touched)

    def run_scenario(self, name: str, vx: float, vy: float, wz: float, duration_s: float) -> dict[str, Any]:
        hist, prev_act, prev_q_des = self.reset_standing()
        start_xy = self.data.qpos[0:2].copy()
        start_yaw = _yaw_from_quat_wxyz(self.data.qpos[3:7])

        ticks = int(round(duration_s * 50.0))
        fell = False
        min_contacts = 4
        air_ticks = 0
        tau_hist = []
        action_delta_hist = []
        max_xy_drift = 0.0

        for _ in range(ticks):
            frame = self._read_obs_frame_53(vx, vy, wz, prev_act)
            obs_265 = hist.push(frame)
            if self.session is not None:
                raw_act = self.session.run(["action"], {"obs": obs_265.reshape(1, -1)})[0][0]
            else:
                raw_act = np.zeros(12, dtype=np.float32)

            clipped_act, q_des = raw_action_to_joint_targets(raw_act, prev_q_des_12=prev_q_des, max_step_rad=0.35)
            action_delta_hist.append(float(np.sqrt(np.mean(np.square(clipped_act - prev_act)))))
            prev_act = clipped_act
            prev_q_des = q_des

            for _ in range(self.substeps_per_policy):
                self._apply_pd_and_step(q_des.astype(np.float64))

            n_con = self._count_feet_in_contact()
            min_contacts = min(min_contacts, n_con)
            if n_con < 4:
                air_ticks += 1

            g_proj = projected_gravity_from_quat_wxyz(self.data.qpos[3:7])
            if float(self.data.qpos[2]) < 0.16 or float(-g_proj[2]) < math.cos(math.radians(45.0)):
                fell = True
                break

            drift = float(np.linalg.norm(self.data.qpos[0:2] - start_xy))
            max_xy_drift = max(max_xy_drift, drift)
            tau_hist.append(np.array([self.data.ctrl[aid] for aid in self.leg_act_ids], dtype=np.float64))

        end_xy = self.data.qpos[0:2].copy()
        end_yaw = _yaw_from_quat_wxyz(self.data.qpos[3:7])
        travel_dist = float(np.linalg.norm(end_xy - start_xy))
        yaw_err_deg = abs(math.degrees(_wrap_angle(end_yaw - start_yaw)))
        yaw_deg_per_m = yaw_err_deg / max(travel_dist, 0.25)

        tau_arr = np.asarray(tau_hist, dtype=np.float64) if tau_hist else np.zeros((1, 12))
        front_rms = float(np.sqrt(np.mean(np.square(tau_arr[:, 0:6]))))
        rear_rms = float(np.sqrt(np.mean(np.square(tau_arr[:, 6:12]))))
        rear_hip_thigh_rms = float(np.sqrt(np.mean(np.square(tau_arr[:, [6, 7, 9, 10]]))))

        return {
            "scenario": name,
            "cmd": [vx, vy, wz],
            "duration_s": duration_s,
            "fell": fell,
            "max_xy_drift_m": round(max_xy_drift, 5),
            "travel_dist_m": round(travel_dist, 4),
            "yaw_err_deg": round(yaw_err_deg, 3),
            "yaw_deg_per_m": round(yaw_deg_per_m, 3),
            "min_feet_in_contact": int(min_contacts),
            "feet_lifted_ticks": int(air_ticks),
            "front_legs_torque_rms_nm": round(front_rms, 3),
            "rear_legs_torque_rms_nm": round(rear_rms, 3),
            "rear_hip_thigh_rms_nm": round(rear_hip_thigh_rms, 3),
            "rear_to_front_torque_ratio": round(rear_rms / max(front_rms, 1e-6), 3),
            "action_rate_rms": round(float(np.mean(action_delta_hist)) if action_delta_hist else 0.0, 4),
        }

    def verify_physics_properties(self) -> dict[str, Any]:
        mujoco.mj_resetData(self.model, self.data)
        self.data.qpos[0:3] = [0.0, 0.0, 0.34]
        self.data.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
        for idx, qv in zip(self.leg_qpos_ids, self.q_def):
            self.data.qpos[idx] = qv
        for idx, qa in zip(self.arm_qpos_ids, self.q_arm_stowed):
            self.data.qpos[idx] = qa
        mujoco.mj_forward(self.model, self.data)
        total_mass = float(np.sum(self.model.body_mass))
        com_rel_base = self.data.subtree_com[self.base_body_id] - self.data.xpos[self.base_body_id]
        return {
            "mujoco_total_mass_kg": round(total_mass, 5),
            "mujoco_com_in_base_m": [round(float(v), 6) for v in com_rel_base],
        }


def main() -> int:
    parser = argparse.ArgumentParser(description="Gate 1 MuJoCo Sim-to-Sim 自动化闭环门禁评测")
    parser.add_argument("--scene", type=Path, default=PKG_ROOT / "assets/mjcf/scene_composite.xml")
    parser.add_argument("--onnx", type=Path, default=None, help="导出的 policy.onnx 路径")
    parser.add_argument("--deploy-yaml", type=Path, default=None, help="导出的 deploy.yaml 路径")
    parser.add_argument("--zero-policy-smoke", action="store_true", help="使用零动作做物理模型与静态站立冒烟验证")
    parser.add_argument("--report-out", type=Path, default=None, help="JSON 报告输出路径")
    args = parser.parse_args()

    if not args.zero_policy_smoke and args.onnx is None:
        parser.error("正式评测必须提供 --onnx，或使用 --zero-policy-smoke 做零策略物理冒烟")

    evaluator = MuJoCoCompositeEvaluator(args.scene, onnx_path=args.onnx, deploy_yaml=args.deploy_yaml)
    phys = evaluator.verify_physics_properties()

    if args.zero_policy_smoke:
        stand = evaluator.run_scenario("zero_policy_pd_stand_3s", 0.0, 0.0, 0.0, duration_s=3.0)
        report = {"mode": "zero_policy_smoke", "physics": phys, "scenarios": [stand], "passed": not stand["fell"]}
    else:
        s_stand = evaluator.run_scenario("stand_still_10s", 0.0, 0.0, 0.0, duration_s=10.0)
        s_fwd = evaluator.run_scenario("forward_straight_6s", 0.40, 0.0, 0.0, duration_s=6.0)
        s_rev = evaluator.run_scenario("reverse_straight_6s", -0.30, 0.0, 0.0, duration_s=6.0)
        gate_checks = {
            "no_fall": not (s_stand["fell"] or s_fwd["fell"] or s_rev["fell"]),
            "stand_drift_lt_1cm": s_stand["max_xy_drift_m"] < 0.01,
            "stand_zero_stepping": s_stand["feet_lifted_ticks"] == 0,
            "forward_yaw_lt_2deg_per_m": s_fwd["yaw_deg_per_m"] < 2.0 and s_fwd["travel_dist_m"] > 1.5,
            "reverse_yaw_lt_2deg_per_m": s_rev["yaw_deg_per_m"] < 2.0 and s_rev["travel_dist_m"] > 1.0,
        }
        report = {
            "mode": "gate1_full_benchmark",
            "physics": phys,
            "scenarios": [s_stand, s_fwd, s_rev],
            "gate1_checks": gate_checks,
            "passed": all(gate_checks.values()),
        }

    print(json.dumps(report, ensure_ascii=False, indent=2))
    if args.report_out is not None:
        args.report_out.parent.mkdir(parents=True, exist_ok=True)
        args.report_out.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())

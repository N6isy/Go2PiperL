"""统一物理安全、PiPER-L 官方 URDF 三段式 IK 与 Go2 28 部件快速碰撞筛选栈。

无论 6-DoF 抓取候选来自后端 A（点云对跖力闭合）还是后端 B（神经 6-DoF 网络），
都必须经过本模块三大硬性门禁后方可输出：
  1. 真实原厂指尖 STL（finger_contact_geometry.py）离支撑地面 >= 4 mm（绝不戳地）；
  2. PiPER-L 官方 URDF（PiperLModel）连续三段式 IK：pregrasp -> grasp -> lift 可达且无腕部翻转；
  3. Go2 28 部件精确 OBB 碰撞包络（go2_stationary_scene.json）全路径快速防撞检查。
"""
from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any
import numpy as np
from scipy.spatial.transform import Rotation

from piper_l_task.finger_contact_geometry import finger_support_clearance
from piper_l_task.model import PiperLModel
from .models import FilteredGraspSolution, GraspCandidate6DoF, LocalPointCloudScene

PIPER_ROOT = Path(__file__).resolve().parents[1]


class Go2Body28OBBChecker:
    """加载 go2_stationary_scene.json 的 28 个精确 OBB 盒子，做毫秒级连杆防撞初筛。"""

    def __init__(self, scene_json: Path | None = None, margin_m: float = 0.008) -> None:
        path = (scene_json or (PIPER_ROOT / "config" / "go2_stationary_scene.json")).resolve()
        doc = json.loads(path.read_text(encoding="utf-8"))
        self.margin_m = float(margin_m)
        self.boxes: list[tuple[str, np.ndarray, np.ndarray, np.ndarray]] = []
        for obs in doc.get("base_obstacles", []):
            # base_link 固定接触板件（底座自身法兰所坐的 mount plate）豁免基座自身连接点碰撞
            name = str(obs["name"])
            t = np.asarray(obs["base_from_box"], dtype=np.float64)
            dims = np.asarray(obs["dimensions_m"], dtype=np.float64)
            # 预计算世界点到盒子局部坐标的旋转与半边长
            r_inv = t[:3, :3].T
            center = t[:3, 3]
            half_ext = 0.5 * dims + self.margin_m
            self.boxes.append((name, r_inv, center, half_ext))

    def _link_sample_points(self, model: PiperLModel, q: np.ndarray, opening_m: float) -> np.ndarray:
        """利用官方 URDF 关节链正运动学，沿连杆 3..6 及夹爪外廓均匀采样防撞检查点。"""
        t = np.eye(4, dtype=np.float64)
        joint_pts: list[np.ndarray] = []
        for origin, axis, angle in zip(model.origins, model.axes, q):
            turn = np.eye(4, dtype=np.float64)
            turn[:3, :3] = Rotation.from_rotvec(axis * angle).as_matrix()
            t = t @ origin @ turn
            joint_pts.append(t[:3, 3].copy())
        flange = t
        tcp = flange @ model.flange_from_tcp

        samples: list[np.ndarray] = []
        # 连杆 2->3->4->5->6 及 link6->tcp 的骨骼插值采样点（跳过与安装底板固连的 base/link1）
        chain = [joint_pts[2], joint_pts[3], joint_pts[4], joint_pts[5], tcp[:3, 3]]
        for a, b in zip(chain[:-1], chain[1:]):
            for alpha in (0.25, 0.5, 0.75, 1.0):
                samples.append((1.0 - alpha) * a + alpha * b)

        # 夹爪本体外廓与左右两指尖关键角点
        half_w = 0.5 * opening_m + 0.012
        for dz in (-0.11, -0.055, -0.015, 0.002):
            for dy in (-half_w, 0.0, half_w):
                for dx in (-0.018, 0.018):
                    p_local = np.array([dx, dy, dz, 1.0], dtype=np.float64)
                    samples.append((tcp @ p_local)[:3])
        return np.asarray(samples, dtype=np.float64)

    def min_clearance_m(self, model: PiperLModel, q: np.ndarray, opening_m: float) -> float:
        """返回采样点集到 Go2 28 部件包络（含安全余量）的最小有符号距离（<0 表示碰撞）。"""
        pts = self._link_sample_points(model, q, opening_m)
        min_clear = float("inf")
        for _, r_inv, center, half_ext in self.boxes:
            local = np.abs((pts - center) @ r_inv.T) - half_ext  # (M, 3)
            outside = np.maximum(local, 0.0)
            out_dist = np.linalg.norm(outside, axis=1)
            in_dist = np.minimum(np.max(local, axis=1), 0.0)
            signed = out_dist + in_dist
            box_min = float(np.min(signed))
            if box_min < min_clear:
                min_clear = box_min
                if min_clear < -0.001:
                    return min_clear
        return min_clear


class PiperGo2SafetyFilter:
    """结合真实指尖 STL 离地校验 + PiPER-L URDF 三段式 IK + Go2 28 部件碰撞初筛。"""

    def __init__(
        self,
        *,
        piper_root: Path = PIPER_ROOT,
        min_ground_clearance_m: float = 0.006,
        max_floor_lift_m: float = 0.018,
        max_pre_to_grasp_joint_step_deg: float = 48.0,
        go2_margin_m: float = 0.008,
    ) -> None:
        self.piper_root = Path(piper_root).resolve()
        tcp_doc = json.loads((self.piper_root / "config" / "tcp_nominal_stock.json").read_text(encoding="utf-8"))
        self.flange_from_tcp = np.asarray(tcp_doc["flange_from_tcp"], dtype=np.float64)
        self.model = PiperLModel(flange_from_tcp=self.flange_from_tcp)
        self.go2_checker = Go2Body28OBBChecker(
            self.piper_root / "config" / "go2_stationary_scene.json",
            margin_m=go2_margin_m,
        )
        self.min_ground_clearance_m = float(min_ground_clearance_m)
        self.max_floor_lift_m = float(max_floor_lift_m)
        self.max_pre_to_grasp_rad = math.radians(max_pre_to_grasp_joint_step_deg)

    def _safe_floor_adjusted_candidate(
        self,
        cand: GraspCandidate6DoF,
        scene: LocalPointCloudScene,
    ) -> tuple[GraspCandidate6DoF, float, float] | None:
        """检查真实 STL 指尖离支撑平面净空；若略微触地且可安全微抬则自动修正，否则淘汰。"""
        pn = scene.support_plane_normal
        pd = scene.support_plane_offset
        clear0 = finger_support_clearance(cand.tcp_pose, cand.approach_opening_m, pn, pd)
        if clear0 >= self.min_ground_clearance_m:
            return cand, clear0, 0.0

        needed = (self.min_ground_clearance_m + 0.0015) - clear0
        if needed > self.max_floor_lift_m:
            return None
        # 微抬后 TCP 必须仍然低于物体顶部至少 6mm，保证可靠包覆夹持
        new_tcp = cand.tcp_pose.copy()
        new_tcp[:3, 3] = new_tcp[:3, 3] + needed * pn
        new_tcp_h = float(new_tcp[:3, 3] @ pn + pd)
        if new_tcp_h > scene.object_height_m - 0.005:
            return None
        new_clear = finger_support_clearance(new_tcp, cand.approach_opening_m, pn, pd)
        if new_clear < self.min_ground_clearance_m:
            return None

        new_pre = cand.pregrasp_pose.copy()
        new_pre[:3, 3] = new_pre[:3, 3] + needed * pn
        new_lift = cand.lift_pose.copy()
        new_lift[:3, 3] = new_lift[:3, 3] + needed * pn
        adjusted = GraspCandidate6DoF(
            tcp_pose=new_tcp,
            pregrasp_pose=new_pre,
            lift_pose=new_lift,
            width_m=cand.width_m,
            approach_opening_m=cand.approach_opening_m,
            close_target_m=cand.close_target_m,
            score=cand.score,
            contact_p1_base=cand.contact_p1_base,
            contact_p2_base=cand.contact_p2_base,
            grasp_mode=cand.grasp_mode,
            approach_tilt_deg=cand.approach_tilt_deg,
            backend=cand.backend,
            diagnostics=dict(cand.diagnostics, floor_lifted_m=round(needed, 4)),
        )
        return adjusted, new_clear, needed

    def _path_min_go2_clearance(self, q_a: np.ndarray, q_b: np.ndarray, opening_m: float, steps: int = 5) -> float:
        min_c = float("inf")
        for i in range(steps + 1):
            alpha = i / float(steps)
            q_mid = (1.0 - alpha) * q_a + alpha * q_b
            c = self.go2_checker.min_clearance_m(self.model, q_mid, opening_m)
            if c < min_c:
                min_c = c
                if min_c < 0.0:
                    return min_c
        return min_c

    def _solve_ik_warm(self, pose: np.ndarray, seed: np.ndarray, fallback_attempts: int = 4) -> np.ndarray:
        """优先用单次热启动求平滑近邻解（避免无谓跑满多次随机初值），失败时自动多初值重试。"""
        try:
            return np.asarray(self.model.ik(pose, seed, attempts=1).joints_rad, dtype=np.float64)
        except ValueError:
            return np.asarray(self.model.ik(pose, seed, attempts=fallback_attempts).joints_rad, dtype=np.float64)

    def filter_and_rank(
        self,
        candidates: list[GraspCandidate6DoF],
        scene: LocalPointCloudScene,
        q_start_rad: list[float] | np.ndarray,
        *,
        max_solutions: int = 3,
        ik_attempts: int = 4,
    ) -> tuple[list[FilteredGraspSolution], dict[str, int]]:
        """批量校验候选 6-DoF 抓取并按综合得分排序返回最优可行解列表与淘汰统计。"""
        q0 = np.asarray(self.model.validate(q_start_rad), dtype=np.float64)
        stats = {
            "input_candidates": len(candidates),
            "rejected_width": 0,
            "rejected_floor_stl": 0,
            "rejected_ik": 0,
            "rejected_wrist_flip": 0,
            "rejected_go2_collision": 0,
            "passed": 0,
        }
        solutions: list[FilteredGraspSolution] = []

        for cand in candidates:
            if not (0.010 <= cand.approach_opening_m <= 0.095):
                stats["rejected_width"] += 1
                continue
            floor_res = self._safe_floor_adjusted_candidate(cand, scene)
            if floor_res is None:
                stats["rejected_floor_stl"] += 1
                continue
            cand_adj, floor_clear, lifted_m = floor_res

            # 连续三段式 IK: q0 -> q_pre -> q_grasp -> q_lift（热启动优先，秒出平滑解）
            try:
                q_pre = self._solve_ik_warm(cand_adj.pregrasp_pose, q0, fallback_attempts=ik_attempts)
                q_grasp = self._solve_ik_warm(cand_adj.tcp_pose, q_pre, fallback_attempts=3)
                q_lift = self._solve_ik_warm(cand_adj.lift_pose, q_grasp, fallback_attempts=2)
            except ValueError:
                stats["rejected_ik"] += 1
                continue

            # 防止 pregrasp -> grasp 下压阶段出现腕部剧烈翻转
            if float(np.max(np.abs(q_grasp - q_pre))) > self.max_pre_to_grasp_rad:
                stats["rejected_wrist_flip"] += 1
                continue

            # 28 部件 Go2 机身包络全段防撞检验
            c1 = self._path_min_go2_clearance(q0, q_pre, cand_adj.approach_opening_m, steps=5)
            if c1 < 0.0:
                stats["rejected_go2_collision"] += 1
                continue
            c2 = self._path_min_go2_clearance(q_pre, q_grasp, cand_adj.approach_opening_m, steps=4)
            if c2 < 0.0:
                stats["rejected_go2_collision"] += 1
                continue
            c3 = self._path_min_go2_clearance(q_grasp, q_lift, cand_adj.approach_opening_m, steps=4)
            if c3 < 0.0:
                stats["rejected_go2_collision"] += 1
                continue

            min_go2_c = min(c1, c2, c3)
            travel = float(np.linalg.norm(q_pre - q0) + np.linalg.norm(q_grasp - q_pre))
            # 融合几何质量、平滑关节行程与狗头安全净空余量
            smooth_bonus = max(0.0, 1.0 - travel / 4.5)
            clear_bonus = min(1.0, min_go2_c / 0.05)
            total_score = 0.72 * cand_adj.score + 0.18 * smooth_bonus + 0.10 * clear_bonus

            stats["passed"] += 1
            solutions.append(
                FilteredGraspSolution(
                    candidate=cand_adj,
                    q_start_rad=tuple(float(x) for x in q0),
                    q_pregrasp_rad=tuple(float(x) for x in q_pre),
                    q_grasp_rad=tuple(float(x) for x in q_grasp),
                    q_lift_rad=tuple(float(x) for x in q_lift),
                    finger_ground_clearance_m=float(floor_clear),
                    go2_min_clearance_m=float(min_go2_c),
                    joint_travel_rad=float(travel),
                    total_score=float(total_score),
                    lifted_for_floor_m=float(lifted_m),
                )
            )
            if len(solutions) >= max_solutions * 2:
                break

        solutions.sort(key=lambda s: s.total_score, reverse=True)
        return solutions[:max_solutions], stats


def _interpolate_joint_segment(q_from: np.ndarray, q_to: np.ndarray, max_step_deg: float = 1.0) -> list[list[float]]:
    max_delta = float(np.max(np.abs(q_to - q_from)))
    steps = max(1, int(math.ceil(max_delta / math.radians(max_step_deg))))
    return [((1.0 - i / steps) * q_from + (i / steps) * q_to).tolist() for i in range(1, steps + 1)]


def export_offline_proposal_dict(
    solution: FilteredGraspSolution,
    scene: LocalPointCloudScene,
    *,
    carry_only: bool = True,
) -> dict[str, Any]:
    """将 6-DoF 可行解导出为兼容原厂 MoveIt 碰撞校验器的标准 Proposal JSON 字典。"""
    q0 = np.asarray(solution.q_start_rad, dtype=np.float64)
    q_pre = np.asarray(solution.q_pregrasp_rad, dtype=np.float64)
    q_grasp = np.asarray(solution.q_grasp_rad, dtype=np.float64)
    q_lift = np.asarray(solution.q_lift_rad, dtype=np.float64)
    cand = solution.candidate

    seg_pre = _interpolate_joint_segment(q0, q_pre, max_step_deg=1.0)
    seg_insert = _interpolate_joint_segment(q_pre, q_grasp, max_step_deg=1.0)
    stages: list[dict[str, Any]] = [
        dict(
            phase="set_pregrasp_width",
            type="GRIPPER_PROPOSAL",
            target_width_m=cand.approach_opening_m,
            force_n=None,
            contact_permitted=False,
            note="6-DoF grasp backend proposal; requires MoveIt collision check",
        ),
        dict(
            phase="move_to_pregrasp_6dof",
            type="ARM_JOINT_PROPOSAL",
            from_joints_rad=q0.tolist(),
            command_joints_rad=seg_pre,
            goal_joints_rad=q_pre.tolist(),
            contact_permitted=False,
            collision_checked=False,
        ),
        dict(
            phase="insert_to_grasp_6dof",
            type="ARM_JOINT_PROPOSAL",
            from_joints_rad=q_pre.tolist(),
            command_joints_rad=seg_insert,
            goal_joints_rad=q_grasp.tolist(),
            contact_permitted=False,
            collision_checked=False,
        ),
        dict(
            phase="close_on_target_6dof",
            type="GRIPPER_PROPOSAL",
            target_width_m=cand.close_target_m,
            force_n=None,
            contact_permitted=True,
            note="6-DoF grasp closure proposal",
        ),
    ]
    cmd_count = len(seg_pre) + len(seg_insert)
    if not carry_only:
        seg_lift = _interpolate_joint_segment(q_grasp, q_lift, max_step_deg=1.0)
        cmd_count += len(seg_lift)
        stages.append(
            dict(
                phase="lift_6dof",
                type="ARM_JOINT_PROPOSAL",
                from_joints_rad=q_grasp.tolist(),
                command_joints_rad=seg_lift,
                goal_joints_rad=q_lift.tolist(),
                contact_permitted=True,
                collision_checked=False,
            )
        )

    return dict(
        kind="PIPER_L_FULL_GRASP_OFFLINE_PROPOSAL",
        schema_version=2,
        units="m_rad",
        grasp_backend=cand.backend,
        grasp_mode=cand.grasp_mode,
        target_class=scene.class_hint,
        task_mode="pick-carry-held" if carry_only else "grasp-and-lift",
        start_joints_rad=q0.tolist(),
        stage_count=len(stages),
        command_count=cmd_count,
        stages=stages,
        grasp_6dof_summary=dict(
            tcp_pose_base=cand.tcp_pose.tolist(),
            width_m=round(cand.width_m, 4),
            approach_opening_m=round(cand.approach_opening_m, 4),
            close_target_m=round(cand.close_target_m, 4),
            approach_tilt_deg=round(cand.approach_tilt_deg, 2),
            finger_ground_clearance_m=round(solution.finger_ground_clearance_m, 4),
            go2_min_clearance_m=round(solution.go2_min_clearance_m, 4),
            joint_travel_rad=round(solution.joint_travel_rad, 3),
            total_score=round(solution.total_score, 4),
        ),
        full_trajectory_collision_checked=False,
        hardware_execution_permitted=False,
        authorization="NONE: OFFLINE 6-DOF PROPOSAL ONLY",
    )

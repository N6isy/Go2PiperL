#!/usr/bin/env python3
"""纯板端 6-DoF 抓取全链路离线联调验证脚本（零 CAN、零电机运动）。

模式 1 (--mode solve): 运行在板端视觉容器环境 (run_board_vision.sh)，
  调用本机 127.0.0.1:18870 原生 TensorRT FP16 拿掩膜 + 纯板端 grasp_6dof 求解，
  将每帧轨迹与支撑平面导出至 --plan-json。

模式 2 (--mode moveit): 运行在板端 ROS 2 MoveIt 离线环境 (ROS_DOMAIN_ID=51, ROS_LOCALHOST_ONLY=1)，
  将 --plan-json 中的每条 6-DoF 轨迹注入真实 MoveIt 28 部件 Go2 机身 + 相机支架网格 + 实测支撑地面场景，
  按 batch_size=6 逐点调用 /piper_l/check_state_validity 验收真实 MoveIt FCL 碰撞通过率。
"""
from __future__ import annotations

import argparse
from collections import defaultdict
import json
import math
import os
from pathlib import Path
import sys
import time
from typing import Any

import numpy as np

PIPER_ROOT = Path(__file__).resolve().parents[1]
for _p in (
    PIPER_ROOT,
    PIPER_ROOT.parent / "src" / "d1_manipulation" / "python",
    PIPER_ROOT.parent / "runtime" / "perception_runtime_v1",
):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))


def run_board_solve(max_per_class: int, plan_json: Path) -> int:
    from piper_l_task.d1_perception import D1Perception
    from grasp_6dof.antipodal_sampler import AntipodalPointCloudGraspGenerator
    from grasp_6dof.pointcloud import compute_base_from_camera, extract_local_scene_from_rgbd
    from grasp_6dof.safety_filter import PiperGo2SafetyFilter, export_offline_proposal_dict

    hand_eye = json.loads((PIPER_ROOT / "config" / "hand_eye_20261024.json").read_text(encoding="utf-8"))
    out_dir = PIPER_ROOT / "output"
    by_cls: dict[str, list[Path]] = defaultdict(list)

    for npz_p in sorted(out_dir.glob("desktop_run_*/top_observe/coarse_hint/rgbd.npz"), reverse=True):
        sess = npz_p.parents[2]
        sm_p = sess / "selected_model.json"
        if not (sm_p.is_file() and (npz_p.parent / "sample.json").is_file() and (npz_p.parent / "metadata.json").is_file()):
            continue
        doc = json.loads(sm_p.read_text(encoding="utf-8"))
        t_cls = str(doc.get("target_class", ""))
        if not t_cls:
            mf = str(doc.get("model_file", ""))
            sz = int(doc.get("inference_image_size", 0))
            if "paper_objects" in mf:
                t_cls = "zucchini"
            elif sz == 640:
                t_cls = "bowl"
            elif sz == 960:
                t_cls = "yellow_cube"
        if t_cls in ("yellow_cube", "bowl", "zucchini") and len(by_cls[t_cls]) < max_per_class:
            by_cls[t_cls].append(npz_p)

    gen = AntipodalPointCloudGraspGenerator()
    flt = PiperGo2SafetyFilter()
    plans: list[dict[str, Any]] = []
    summary: dict[str, Any] = {}

    for target in ("yellow_cube", "bowl", "zucchini"):
        perc = D1Perception(target)
        assert perc.runtime.segmenter._remote_ready, f"{target} 未连上板端 18870 TensorRT 服务"
        paths = by_cls.get(target, [])
        t_trt_list, t_pc_list, t_gen_list, t_flt_list = [], [], [], []
        ok_cnt = 0

        for npz_p in paths:
            sess_name = npz_p.parents[2].name
            sample = json.loads((npz_p.parent / "sample.json").read_text(encoding="utf-8"))
            meta = json.loads((npz_p.parent / "metadata.json").read_text(encoding="utf-8"))
            k = meta["intrinsics"]
            scale = float(meta.get("depth_scale_m", 0.001))
            with np.load(npz_p, allow_pickle=False) as rec:
                color = rec["color_bgr"].copy()
                depth_m = rec["depth_u16"].astype(np.float32) * scale

            t0 = time.perf_counter()
            raw_items = perc.runtime.segmenter.predict(color)
            t1 = time.perf_counter()
            assert perc.runtime.segmenter._remote_ready, "推理期间退回 CPU"
            hits = [d for d in raw_items if d.class_name == target]
            if not hits:
                continue
            best_det = max(hits, key=lambda d: d.confidence)

            base_from_cam = compute_base_from_camera(sample, meta, hand_eye, strict_stationary_check=False)
            scene = extract_local_scene_from_rgbd(depth_m, k, base_from_cam, best_det.mask, class_hint=target)
            t2 = time.perf_counter()
            cands = gen.generate(scene)
            t3 = time.perf_counter()
            if not cands:
                continue
            sols, flt_stats = flt.filter_and_rank(cands, scene, sample["joints_rad"], max_solutions=2, ik_attempts=4)
            t4 = time.perf_counter()
            if not sols:
                continue
            best_sol = sols[0]
            ok_cnt += 1
            t_trt_list.append((t1 - t0) * 1000.0)
            t_pc_list.append((t2 - t1) * 1000.0)
            t_gen_list.append((t3 - t2) * 1000.0)
            t_flt_list.append((t4 - t3) * 1000.0)

            prop = export_offline_proposal_dict(best_sol, scene, carry_only=False)
            plans.append(
                dict(
                    session=sess_name,
                    target=target,
                    mode=best_sol.candidate.grasp_mode,
                    plane_normal=scene.support_plane_normal.tolist(),
                    plane_offset=float(scene.support_plane_offset),
                    approach_opening_m=float(best_sol.candidate.approach_opening_m),
                    close_target_m=float(best_sol.candidate.close_target_m),
                    finger_ground_clearance_mm=round(best_sol.finger_ground_clearance_m * 1000.0, 2),
                    go2_obb_clearance_mm=round(best_sol.go2_min_clearance_m * 1000.0, 2),
                    proposal=prop,
                )
            )

        summary[target] = dict(
            tested=len(paths),
            solved=ok_cnt,
            avg_trt_ms=round(float(np.mean(t_trt_list)), 1) if t_trt_list else None,
            avg_pc_ms=round(float(np.mean(t_pc_list)), 1) if t_pc_list else None,
            avg_gen_ms=round(float(np.mean(t_gen_list)), 1) if t_gen_list else None,
            avg_ik_obb_ms=round(float(np.mean(t_flt_list)), 1) if t_flt_list else None,
            avg_total_board_ms=round(
                float(np.mean(np.array(t_trt_list) + np.array(t_pc_list) + np.array(t_gen_list) + np.array(t_flt_list))),
                1,
            )
            if t_trt_list
            else None,
        )

    plan_json.parent.mkdir(parents=True, exist_ok=True)
    plan_json.write_text(json.dumps(dict(board_solve_summary=summary, plans=plans), indent=2, ensure_ascii=False) + "\n")
    print(json.dumps(summary, indent=2, ensure_ascii=False), flush=True)
    return 0


def run_board_moveit_audit(plan_json: Path) -> int:
    if os.environ.get("ROS_DOMAIN_ID") != "51" or os.environ.get("ROS_LOCALHOST_ONLY") != "1":
        raise RuntimeError("必须在隔离域 ROS_DOMAIN_ID=51 ROS_LOCALHOST_ONLY=1 下执行 MoveIt 离线校验")

    import rclpy
    from geometry_msgs.msg import Pose
    from moveit_msgs.msg import CollisionObject
    from moveit_msgs.srv import ApplyPlanningScene, GetStateValidity
    from shape_msgs.msg import SolidPrimitive
    from scipy.spatial.transform import Rotation

    from piper_l_task.geometry import rotation_from_up
    from piper_l_task.table_support import apply_fixed_table_support
    from tools.check_full_grasp_moveit import call_validity_batch

    doc = json.loads(plan_json.read_text(encoding="utf-8"))
    plans = doc["plans"]

    rclpy.init()
    node = rclpy.create_node("grasp_6dof_offline_moveit_audit")
    validity = node.create_client(GetStateValidity, "/piper_l/check_state_validity")
    scene_srv = node.create_client(ApplyPlanningScene, "/piper_l/apply_planning_scene")

    def call_sync(client, req, timeout_s=5.0):
        fut = client.call_async(req)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=timeout_s)
        if not fut.done() or fut.result() is None:
            raise TimeoutError("MoveIt service timeout")
        return fut.result()

    try:
        if not validity.wait_for_service(timeout_sec=10.0) or not scene_srv.wait_for_service(timeout_sec=10.0):
            raise RuntimeError("MoveIt /piper_l/check_state_validity 服务未就绪")

        joint_names = [f"joint{i}" for i in range(1, 7)] + ["gripper"]
        results_by_cls: dict[str, dict[str, Any]] = defaultdict(lambda: {"total": 0, "moveit_pass": 0, "avg_ms": [], "details": []})

        for item in plans:
            t0 = time.perf_counter()
            n = np.asarray(item["plane_normal"], dtype=np.float64)
            n /= np.linalg.norm(n)
            offset = float(item["plane_offset"])
            table_quat = Rotation.from_matrix(rotation_from_up(n)).as_quat()

            # 注入真实地面碰撞板（含 2mm 保守垫高）并设置固定支撑 ACM
            co = CollisionObject(id="grasp_table", operation=CollisionObject.ADD)
            co.header.frame_id = "base_link"
            co.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[2.0, 2.0, 0.5])]
            pose = Pose()
            center = -(offset + 0.25 - 0.002) * n
            pose.position.x, pose.position.y, pose.position.z = map(float, center)
            pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = map(float, table_quat)
            co.primitive_poses = [pose]
            req_scene = ApplyPlanningScene.Request()
            req_scene.scene.is_diff = True
            req_scene.scene.world.collision_objects = [co]
            if not call_sync(scene_srv, req_scene).success:
                raise RuntimeError("ApplyPlanningScene 失败")
            apply_fixed_table_support(node, lambda f: (rclpy.spin_until_future_complete(node, f, timeout_sec=5.0), f.result())[1], scene_srv, table_name="grasp_table")

            # 收集整条轨迹 (q_start -> pregrasp -> grasp -> lift) 所有关键路径点（每 2° 抽检一次确保覆盖且迅速）
            opening = float(item["approach_opening_m"])
            close_w = float(item["close_target_m"])
            reqs = []
            meta_pts = []
            for st in item["proposal"]["stages"]:
                if st["type"] != "ARM_JOINT_PROPOSAL":
                    continue
                phase = st["phase"]
                gap = close_w if phase == "lift_6dof" else opening
                pts = st["command_joints_rad"]
                # 抽样每 2 步 + 必含首尾端点
                idxs = sorted(set(list(range(0, len(pts), 2)) + [len(pts) - 1]))
                for idx in idxs:
                    q = pts[idx]
                    r = GetStateValidity.Request()
                    r.robot_state.joint_state.name = joint_names
                    r.robot_state.joint_state.position = [float(x) for x in q] + [gap]
                    reqs.append(r)
                    meta_pts.append((phase, idx))

            resps = call_validity_batch(lambda dt: rclpy.spin_once(node, timeout_sec=dt), validity, reqs, batch_size=6)
            invalid_contacts = []
            for (phase, idx), resp in zip(meta_pts, resps):
                if not resp.valid:
                    pairs = sorted({f"{c.contact_body_1}<->{c.contact_body_2}" for c in resp.contacts})
                    invalid_contacts.append(dict(phase=phase, idx=idx, contacts=pairs[:4]))

            dt_ms = round((time.perf_counter() - t0) * 1000.0, 1)
            cls_rec = results_by_cls[item["target"]]
            cls_rec["total"] += 1
            passed = len(invalid_contacts) == 0
            if passed:
                cls_rec["moveit_pass"] += 1
            cls_rec["avg_ms"].append(dt_ms)
            cls_rec["details"].append(
                dict(
                    session=item["session"],
                    mode=item["mode"],
                    checked_states=len(reqs),
                    moveit_valid=passed,
                    invalid_count=len(invalid_contacts),
                    first_invalid=invalid_contacts[0] if invalid_contacts else None,
                    audit_ms=dt_ms,
                )
            )

        out_summary = {}
        for k, v in results_by_cls.items():
            out_summary[k] = dict(
                total=v["total"],
                moveit_fcl_pass=v["moveit_pass"],
                pass_rate=round(v["moveit_pass"] / max(v["total"], 1), 4),
                avg_moveit_audit_ms=round(float(np.mean(v["avg_ms"])), 1) if v["avg_ms"] else None,
                failures=[d for d in v["details"] if not d["moveit_valid"]],
            )
        print(json.dumps(out_summary, indent=2, ensure_ascii=False), flush=True)
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--mode", choices=("solve", "moveit"), required=True)
    ap.add_argument("--max-per-class", type=int, default=5)
    ap.add_argument("--plan-json", type=Path, default=Path("/tmp/grasp_6dof_board_eval.json"))
    args = ap.parse_args()
    if args.mode == "solve":
        return run_board_solve(args.max_per_class, args.plan_json)
    return run_board_moveit_audit(args.plan_json)


if __name__ == "__main__":
    raise SystemExit(main())

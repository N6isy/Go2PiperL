#!/usr/bin/env python3
"""在已拉回本地的真机板端步骤 06 首次俯视粗观察（top_observe/coarse_hint）样本上，
运行单帧 6-DoF 点云抓取离线回放 Benchmark，输出量化指标 JSON 与 3D→2D 夹爪可视化拼图。
"""
from __future__ import annotations

import argparse
from collections import defaultdict
import json
from pathlib import Path
import sys
import time
from typing import Any

import cv2
import numpy as np

PIPER_ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = PIPER_ROOT.parents[1]
VISION_ROOT = REPO_ROOT / "vision"
for _p in (PIPER_ROOT, VISION_ROOT, REPO_ROOT / "manipulation" / "src" / "d1_manipulation" / "python"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from grasp_6dof.antipodal_sampler import AntipodalPointCloudGraspGenerator  # noqa: E402
from grasp_6dof.pointcloud import compute_base_from_camera, extract_local_scene_from_rgbd  # noqa: E402
from grasp_6dof.safety_filter import PiperGo2SafetyFilter, export_offline_proposal_dict  # noqa: E402
from perception_runtime.config import load_config  # noqa: E402
from perception_runtime.segmenter import YoloSegmenter  # noqa: E402


def _project_pts(pts_base: np.ndarray, base_from_cam: np.ndarray, k: dict[str, Any]) -> np.ndarray:
    cam_from_base = np.linalg.inv(base_from_cam)
    pc = pts_base @ cam_from_base[:3, :3].T + cam_from_base[:3, 3]
    z = np.maximum(pc[:, 2], 1e-4)
    u = pc[:, 0] * float(k["fx"]) / z + float(k["cx"])
    v = pc[:, 1] * float(k["fy"]) / z + float(k["cy"])
    return np.column_stack((u, v))


def _draw_gripper_overlay(
    bgr: np.ndarray,
    mask: np.ndarray,
    solution,
    base_from_cam: np.ndarray,
    k: dict[str, Any],
    label_text: str,
) -> np.ndarray:
    vis = bgr.copy()
    overlay = vis.copy()
    overlay[mask > 0] = (0, 210, 120)
    vis = cv2.addWeighted(overlay, 0.28, vis, 0.72, 0)

    cand = solution.candidate
    tcp = cand.tcp_pose
    half_o = 0.5 * cand.approach_opening_m
    # 平行夹爪 3D 骨架关键点（在 TCP 局部系下：+Y 闭合，+Z 接近，-Z 朝腕部）
    local_pts = np.array(
        [
            [0.0, -half_o, 0.002],   # 0: 左指尖
            [0.0, -half_o, -0.045],  # 1: 左指根
            [0.0, +half_o, -0.045],  # 2: 右指根
            [0.0, +half_o, 0.002],   # 3: 右指尖
            [0.0, 0.0, -0.045],      # 4: 手掌中点
            [0.0, 0.0, -0.095],      # 5: 腕部尾端
            [0.0, 0.0, 0.0],         # 6: TCP 抓取中心
        ],
        dtype=np.float64,
    )
    pts_base = local_pts @ tcp[:3, :3].T + tcp[:3, 3]
    uv = _project_pts(pts_base, base_from_cam, k).astype(np.int32)

    # 画夹爪 U 型结构与接近轴（亮洋红/明青高对比配色）
    for a, b, col, th in (
        (0, 1, (255, 0, 255), 3),
        (1, 2, (255, 180, 0), 3),
        (2, 3, (255, 0, 255), 3),
        (5, 4, (0, 255, 255), 3),
    ):
        cv2.line(vis, tuple(uv[a]), tuple(uv[b]), col, th, cv2.LINE_AA)
    cv2.circle(vis, tuple(uv[6]), 5, (0, 0, 255), -1)

    # 画接触点
    cp_uv = _project_pts(np.vstack((cand.contact_p1_base, cand.contact_p2_base)), base_from_cam, k).astype(np.int32)
    cv2.circle(vis, tuple(cp_uv[0]), 4, (0, 255, 0), -1)
    cv2.circle(vis, tuple(cp_uv[1]), 4, (0, 255, 0), -1)

    cv2.rectangle(vis, (0, 0), (vis.shape[1], 34), (20, 20, 20), -1)
    cv2.putText(vis, label_text, (8, 23), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (255, 255, 255), 1, cv2.LINE_AA)
    return vis


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--raw-dir", type=Path, default=VISION_ROOT / "datasets" / "raw_board_go2_rgbd")
    ap.add_argument("--stage-glob", default="desktop_run_*/top_observe/coarse_hint/rgbd.npz")
    ap.add_argument("--max-per-class", type=int, default=15, help="每类最多抽样回放的独立 Session 帧数")
    ap.add_argument("--out-dir", type=Path, default=PIPER_ROOT / "output" / "grasp_6dof_offline_benchmark")
    args = ap.parse_args()

    out_dir = args.out_dir.resolve()
    out_dir.mkdir(parents=True, exist_ok=True)

    hand_eye = json.loads((PIPER_ROOT / "config" / "hand_eye_20261024.json").read_text(encoding="utf-8"))
    cfg = load_config(VISION_ROOT / "configs" / "runtime.yaml", "arm")
    cfg["model"]["confidence"] = 0.50
    cfg["model"]["imgsz"] = 960
    cfg["model"]["device"] = "cpu"  # 兼容驱动待重启环境与板端无 CUDA 容器行为
    seg = YoloSegmenter(
        VISION_ROOT / "weights" / "go2_real_unified_yolo11m_seg.pt",
        cfg,
        VISION_ROOT / ".runtime_cache" / "ultralytics",
    )

    gen = AntipodalPointCloudGraspGenerator()
    flt = PiperGo2SafetyFilter()

    all_npzs = sorted(args.raw_dir.glob(args.stage_glob), reverse=True)
    by_target: dict[str, list[Path]] = defaultdict(list)
    for npz_p in all_npzs:
        sess_dir = npz_p.parents[2]
        sm_path = sess_dir / "selected_model.json"
        if not (sm_path.is_file() and (npz_p.parent / "sample.json").is_file() and (npz_p.parent / "metadata.json").is_file()):
            continue
        doc = json.loads(sm_path.read_text(encoding="utf-8"))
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
        if t_cls in ("yellow_cube", "bowl", "zucchini") and len(by_target[t_cls]) < args.max_per_class:
            by_target[t_cls].append(npz_p)

    print(
        "[BENCH] Selected real coarse_hint sessions:",
        {k: len(v) for k, v in by_target.items()},
        flush=True,
    )

    summary_by_cls: dict[str, dict[str, Any]] = {}
    preview_tiles: list[np.ndarray] = []
    detailed_rows: list[dict[str, Any]] = []

    for cls_name in ("yellow_cube", "bowl", "zucchini"):
        paths = by_target.get(cls_name, [])
        n_total = len(paths)
        n_mask_ok = 0
        n_cand_ok = 0
        n_sol_ok = 0
        t_pc_ms: list[float] = []
        t_gen_ms: list[float] = []
        t_flt_ms: list[float] = []
        floor_clears_mm: list[float] = []
        go2_clears_mm: list[float] = []
        widths_mm: list[float] = []
        modes: dict[str, int] = defaultdict(int)
        fail_reasons: dict[str, int] = defaultdict(int)
        tiles_for_cls = 0

        for npz_p in paths:
            sess_name = npz_p.parents[2].name
            sample = json.loads((npz_p.parent / "sample.json").read_text(encoding="utf-8"))
            meta = json.loads((npz_p.parent / "metadata.json").read_text(encoding="utf-8"))
            k = meta["intrinsics"]
            scale = float(meta.get("depth_scale_m", 0.001))
            with np.load(npz_p, allow_pickle=False) as rec:
                color = rec["color_bgr"].copy()
                depth_m = rec["depth_u16"].astype(np.float32) * scale

            dets = [d for d in seg.predict(color) if d.class_name == cls_name]
            if not dets:
                fail_reasons["no_yolo_mask"] += 1
                continue
            best_det = max(dets, key=lambda d: d.confidence)
            n_mask_ok += 1

            t0 = time.perf_counter()
            try:
                base_from_cam = compute_base_from_camera(sample, meta, hand_eye, strict_stationary_check=False)
                scene = extract_local_scene_from_rgbd(depth_m, k, base_from_cam, best_det.mask, class_hint=cls_name)
            except Exception as exc:
                fail_reasons[f"pc_err:{type(exc).__name__}"] += 1
                continue
            t1 = time.perf_counter()
            cands = gen.generate(scene)
            t2 = time.perf_counter()
            if not cands:
                fail_reasons["no_6dof_candidates"] += 1
                continue
            n_cand_ok += 1

            sols, flt_stats = flt.filter_and_rank(cands, scene, sample["joints_rad"], max_solutions=3, ik_attempts=6)
            t3 = time.perf_counter()
            t_pc_ms.append((t1 - t0) * 1000.0)
            t_gen_ms.append((t2 - t1) * 1000.0)
            t_flt_ms.append((t3 - t2) * 1000.0)

            if not sols:
                fail_reasons[f"filter_rejected:{flt_stats}"] += 1
                detailed_rows.append(dict(session=sess_name, target=cls_name, ok=False, flt_stats=flt_stats))
                continue

            best_sol = sols[0]
            n_sol_ok += 1
            floor_clears_mm.append(best_sol.finger_ground_clearance_m * 1000.0)
            go2_clears_mm.append(best_sol.go2_min_clearance_m * 1000.0)
            widths_mm.append(best_sol.candidate.width_m * 1000.0)
            modes[best_sol.candidate.grasp_mode] += 1

            prop = export_offline_proposal_dict(best_sol, scene, carry_only=True)
            detailed_rows.append(
                dict(
                    session=sess_name,
                    target=cls_name,
                    ok=True,
                    mode=best_sol.candidate.grasp_mode,
                    width_mm=round(best_sol.candidate.width_m * 1000.0, 1),
                    opening_mm=round(best_sol.candidate.approach_opening_m * 1000.0, 1),
                    tilt_deg=round(best_sol.candidate.approach_tilt_deg, 1),
                    floor_clear_mm=round(best_sol.finger_ground_clearance_m * 1000.0, 1),
                    go2_clear_mm=round(best_sol.go2_min_clearance_m * 1000.0, 1),
                    total_ms=round((t3 - t0) * 1000.0, 1),
                    cmd_count=prop["command_count"],
                )
            )
            if tiles_for_cls < 4:
                lbl = (
                    f"{cls_name} [{best_sol.candidate.grasp_mode[:5]}] "
                    f"w={best_sol.candidate.width_m*1000:.0f}mm "
                    f"flr={best_sol.finger_ground_clearance_m*1000:.1f}mm "
                    f"go2={best_sol.go2_min_clearance_m*1000:.0f}mm"
                )
                vis = _draw_gripper_overlay(color, best_det.mask, best_sol, base_from_cam, k, lbl)
                preview_tiles.append(cv2.resize(vis, (420, 236)))
                tiles_for_cls += 1

        summary_by_cls[cls_name] = dict(
            sessions_tested=n_total,
            yolo_mask_ok=n_mask_ok,
            grasp_cand_ok=n_cand_ok,
            safe_ik_go2_ok=n_sol_ok,
            end_to_end_success_rate=round(n_sol_ok / max(n_mask_ok, 1), 4),
            grasp_modes=dict(modes),
            avg_pc_ms=round(float(np.mean(t_pc_ms)), 1) if t_pc_ms else None,
            avg_gen_ms=round(float(np.mean(t_gen_ms)), 1) if t_gen_ms else None,
            avg_filter_ik_ms=round(float(np.mean(t_flt_ms)), 1) if t_flt_ms else None,
            avg_total_6dof_ms=round(float(np.mean(np.array(t_pc_ms) + np.array(t_gen_ms) + np.array(t_flt_ms))), 1)
            if t_pc_ms
            else None,
            avg_width_mm=round(float(np.mean(widths_mm)), 1) if widths_mm else None,
            min_floor_clearance_mm=round(float(np.min(floor_clears_mm)), 1) if floor_clears_mm else None,
            min_go2_clearance_mm=round(float(np.min(go2_clears_mm)), 1) if go2_clears_mm else None,
            failures=dict(fail_reasons),
        )

    # 拼装 3x4 预览拼图（每类 4 张真实粗观察帧 3D→2D 6-DoF 夹爪投影）
    if preview_tiles:
        cols = 4
        while len(preview_tiles) % cols != 0:
            preview_tiles.append(np.zeros_like(preview_tiles[0]))
        rows = [np.hstack(preview_tiles[i : i + cols]) for i in range(0, len(preview_tiles), cols)]
        grid = np.vstack(rows)
        cv2.imwrite(str(out_dir / "grasp_6dof_coarse_preview.jpg"), grid, [cv2.IMWRITE_JPEG_QUALITY, 92])

    report = dict(
        stage_glob=args.stage_glob,
        summary_by_class=summary_by_cls,
        samples=detailed_rows,
    )
    (out_dir / "benchmark_report.json").write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(json.dumps(summary_by_cls, indent=2, ensure_ascii=False), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

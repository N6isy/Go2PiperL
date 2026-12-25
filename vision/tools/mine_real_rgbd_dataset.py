#!/usr/bin/env python3
"""从实机纯原始 rgbd.npz 中自动挖掘、3D 深度尺寸校验并构建三类实例分割数据集（零污染、按 Session 严格隔离）。"""

from __future__ import annotations

import argparse
from collections import Counter, defaultdict
import hashlib
import json
from pathlib import Path
import random
import shutil
import sys
from typing import Any

import cv2
import numpy as np
import yaml

VISION_ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = VISION_ROOT.parent
if str(VISION_ROOT) not in sys.path:
    sys.path.insert(0, str(VISION_ROOT))

from perception_runtime.config import load_config  # noqa: E402
from perception_runtime.depth_filter import DepthFilter  # noqa: E402
from perception_runtime.models import CameraIntrinsics, RawDetection  # noqa: E402
from perception_runtime.segmenter import YoloSegmenter  # noqa: E402

CLASS_NAMES = {0: "bowl", 1: "yellow_cube", 2: "zucchini"}
NAME_TO_ID = {v: k for k, v in CLASS_NAMES.items()}

SIZE_GATES_M = {
    "bowl": (0.065, 0.205),
    "yellow_cube": (0.028, 0.088),
    "zucchini": (0.042, 0.230),
}


def passes_chromatic_gate(color_bgr: np.ndarray, mask: np.ndarray, class_name: str) -> bool:
    """利用实物显著光学色度/亮度与几何长宽比特征过滤黑灰狗头外壳、黑色桌垫、木桌与推车脚伪框。"""
    ys, xs = np.nonzero(mask)
    if xs.size < 25:
        return False
    pixels_bgr = color_bgr[ys, xs]
    b_med = float(np.median(pixels_bgr[:, 0]))
    g_med = float(np.median(pixels_bgr[:, 1]))
    r_med = float(np.median(pixels_bgr[:, 2]))

    hsv_patch = cv2.cvtColor(pixels_bgr.reshape(-1, 1, 3), cv2.COLOR_BGR2HSV).reshape(-1, 3)
    h_med = float(np.median(hsv_patch[:, 0]))
    s_med = float(np.median(hsv_patch[:, 1]))
    v_med = float(np.median(hsv_patch[:, 2]))

    if class_name == "bowl":
        # 几何圆度/紧凑度校验：真碗（即使边缘半截入画）外接旋转矩形长宽比不会呈细长条
        pts = np.column_stack([xs, ys]).astype(np.float32)
        (_, _), (rw, rh), _ = cv2.minAreaRect(pts)
        short_side = max(1.0, min(rw, rh))
        long_side = max(rw, rh)
        if (long_side / short_side) > 2.20:
            return False
        # 全图背景基准亮度：彻底区分高亮白碗 (V > bg_v + 18) 与深暗狗头/雷达罩/黑桌垫 (V < bg_v)
        bg_v = float(np.median(np.max(color_bgr[::4, ::4], axis=2)))
        is_sky_blue_bowl = (
            v_med >= 72.0 and s_med >= 26.0 and (b_med - r_med) >= 16.0 and 82.0 <= h_med <= 132.0
        )
        is_ground_white_bowl = (
            v_med >= max(128.0, bg_v + 18.0)
            and s_med <= 40.0
            and (b_med - r_med) >= -6.0
            and abs(g_med - b_med) <= 18.0
        )
        return bool(is_sky_blue_bowl or is_ground_white_bowl)
    if class_name == "yellow_cube":
        # 明黄色立方体：高红绿、低蓝、高饱和黄相
        return bool(v_med >= 70.0 and s_med >= 65.0 and (r_med - b_med) >= 32.0 and (g_med - b_med) >= 28.0 and 14.0 <= h_med <= 42.0)
    if class_name == "zucchini":
        # 翠绿色西葫芦/豆荚：绿通道严格占优
        return bool(v_med >= 40.0 and s_med >= 42.0 and (g_med - r_med) >= 8.0 and (g_med - b_med) >= 12.0 and 30.0 <= h_med <= 92.0)
    return True


def compute_thumb_signature(bgr: np.ndarray) -> np.ndarray:
    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    small = cv2.resize(gray, (24, 18), interpolation=cv2.INTER_AREA)
    return small.astype(np.float32)


def mask_iou(m1: np.ndarray, m2: np.ndarray) -> float:
    inter = int(np.logical_and(m1, m2).sum())
    if inter == 0:
        return 0.0
    union = int(np.logical_or(m1, m2).sum())
    return inter / max(union, 1)


def mask_to_yolo_polygon(mask: np.ndarray, max_vertices: int = 48) -> list[float] | None:
    h, w = mask.shape[:2]
    mask_u8 = (mask.astype(np.uint8)) * 255
    contours, _ = cv2.findContours(mask_u8, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None
    largest = max(contours, key=cv2.contourArea)
    area = cv2.contourArea(largest)
    if area < 36.0:
        return None
    peri = cv2.arcLength(largest, True)
    eps = 0.0025 * peri
    approx = cv2.approxPolyDP(largest, eps, True)
    while len(approx) > max_vertices and eps < 0.02 * peri:
        eps *= 1.35
        approx = cv2.approxPolyDP(largest, eps, True)
    if len(approx) < 3:
        return None
    pts = approx.reshape(-1, 2).astype(np.float32)
    pts[:, 0] = np.clip(pts[:, 0] / float(w), 0.0, 1.0)
    pts[:, 1] = np.clip(pts[:, 1] / float(h), 0.0, 1.0)
    coords: list[float] = []
    for x, y in pts:
        coords.extend([round(float(x), 5), round(float(y), 5)])
    return coords


def load_rgbd_pair(npz_path: Path) -> tuple[np.ndarray, np.ndarray, CameraIntrinsics] | None:
    meta_path = npz_path.parent / "metadata.json"
    if not meta_path.is_file():
        return None
    try:
        meta = json.loads(meta_path.read_text(encoding="utf-8"))
        k = meta["intrinsics"]
        scale = float(meta.get("depth_scale_m", 0.001))
        with np.load(npz_path, allow_pickle=False) as rec:
            if "color_bgr" not in rec or "depth_u16" not in rec:
                return None
            color = rec["color_bgr"].copy()
            depth_m = rec["depth_u16"].astype(np.float32) * scale
        if color.ndim != 3 or color.shape[2] != 3 or color.shape[:2] != depth_m.shape:
            return None
        intr = CameraIntrinsics(
            fx=float(k["fx"]),
            fy=float(k["fy"]),
            cx=float(k["cx"]),
            cy=float(k["cy"]),
            width=int(k["width"]),
            height=int(k["height"]),
        )
        return color, depth_m, intr
    except Exception:
        return None


def infer_session_and_hint(npz_path: Path, root_dir: Path) -> tuple[str, str | None]:
    rel = npz_path.relative_to(root_dir)
    session = rel.parts[0] if rel.parts else npz_path.parent.name
    session_dir = root_dir / session
    hint_cls = None
    sm = session_dir / "selected_model.json"
    if sm.is_file():
        try:
            doc = json.loads(sm.read_text(encoding="utf-8"))
            mf = str(doc.get("model_file", ""))
            imgsz = int(doc.get("inference_image_size", 0))
            if "paper_objects" in mf:
                hint_cls = "zucchini"
            elif imgsz == 640:
                hint_cls = "bowl"
            elif imgsz == 960:
                hint_cls = "yellow_cube"
        except Exception:
            pass
    return session, hint_cls


def render_preview_grid(samples: list[tuple[Path, Path]], out_jpg: Path) -> None:
    colors = {0: (255, 170, 20), 1: (0, 220, 255), 2: (40, 220, 40)}
    tiles: list[np.ndarray] = []
    for img_p, lbl_p in samples[:16]:
        img = cv2.imread(str(img_p))
        if img is None:
            continue
        h, w = img.shape[:2]
        overlay = img.copy()
        if lbl_p.is_file():
            for line in lbl_p.read_text(encoding="utf-8").splitlines():
                parts = line.strip().split()
                if len(parts) < 7:
                    continue
                cid = int(parts[0])
                coords = np.array([float(v) for v in parts[1:]], dtype=np.float32).reshape(-1, 2)
                pts = np.column_stack([coords[:, 0] * w, coords[:, 1] * h]).astype(np.int32)
                col = colors.get(cid, (255, 255, 255))
                cv2.fillPoly(overlay, [pts], col)
                cv2.polylines(img, [pts], True, col, 2)
                x0, y0 = int(pts[:, 0].min()), max(18, int(pts[:, 1].min()) - 4)
                cv2.putText(img, CLASS_NAMES.get(cid, str(cid)), (x0, y0), cv2.FONT_HERSHEY_SIMPLEX, 0.55, col, 2)
        vis = cv2.addWeighted(overlay, 0.28, img, 0.72, 0)
        vis = cv2.resize(vis, (320, 240))
        tiles.append(vis)
    if not tiles:
        return
    while len(tiles) < 16:
        tiles.append(np.zeros((240, 320, 3), dtype=np.uint8))
    rows = [np.hstack(tiles[r * 4:(r + 1) * 4]) for r in range(4)]
    grid = np.vstack(rows)
    out_jpg.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(out_jpg), grid, [cv2.IMWRITE_JPEG_QUALITY, 92])


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--board-raw", type=Path, default=VISION_ROOT / "datasets" / "raw_board_go2_rgbd")
    ap.add_argument("--local-raw", type=Path, default=REPO_ROOT / "manipulation" / "piper_l" / "output")
    ap.add_argument("--out-dataset", type=Path, default=VISION_ROOT / "datasets" / "go2_real_3cls_seg")
    ap.add_argument("--min-conf", type=float, default=0.66)
    ap.add_argument("--seed", type=int, default=20261209)
    args = ap.parse_args()

    cfg960 = load_config(VISION_ROOT / "configs" / "runtime.yaml", "arm")
    cfg960["model"]["confidence"] = 0.28
    cfg960["model"]["imgsz"] = 960
    cfg960["profile"]["maximum_depth_m"] = 2.50
    cfg960["profile"]["minimum_mask_pixels"] = 45

    cfg640 = load_config(VISION_ROOT / "configs" / "runtime.yaml", "arm")
    cfg640["model"]["confidence"] = 0.28
    cfg640["model"]["imgsz"] = 640

    cache_dir = VISION_ROOT / ".runtime_cache" / "ultralytics"
    model_a_path = REPO_ROOT / "manipulation" / "runtime" / "perception_runtime_v1" / "weights" / "mcislab_trash_collect.pt"
    model_b_path = REPO_ROOT / "manipulation" / "runtime" / "perception_runtime_v1" / "weights" / "paper_objects_dev_best.pt"

    seg_a_960 = YoloSegmenter(model_a_path, cfg960, cache_dir)
    seg_a_640 = YoloSegmenter(model_a_path, cfg640, cache_dir)
    seg_b_960 = YoloSegmenter(model_b_path, cfg960, cache_dir)
    dfilter = DepthFilter(cfg960)

    # 收集所有纯原始任务级 rgbd.npz（排除标定棋盘格目录）
    raw_sources: list[tuple[str, Path, Path]] = []
    if args.board_raw.is_dir():
        for p in sorted(args.board_raw.rglob("rgbd.npz")):
            raw_sources.append(("board", p, args.board_raw))
    if args.local_raw.is_dir():
        for p in sorted(args.local_raw.rglob("rgbd.npz")):
            rel_str = str(p.relative_to(args.local_raw))
            if any(skip in rel_str for skip in ("hand_eye", "height_verify", "big_board", "chessboard", "calib")):
                continue
            if not (rel_str.startswith("desktop_run_") or rel_str.startswith("d1_")):
                continue
            raw_sources.append(("local", p, args.local_raw))

    print(f"[MINE] Found {len(raw_sources)} candidate raw rgbd.npz records.", flush=True)

    # 感知去重 + 双教师 + 3D 物理尺寸验证
    session_records: dict[str, list[dict[str, Any]]] = defaultdict(list)
    session_thumbs: dict[str, list[np.ndarray]] = defaultdict(list)
    stats = Counter()

    for origin, npz_p, base_dir in raw_sources:
        loaded = load_rgbd_pair(npz_p)
        if loaded is None:
            stats["unreadable"] += 1
            continue
        color, depth_m, intr = loaded
        sess_name, hint_cls = infer_session_and_hint(npz_p, base_dir)
        sess_key = f"{origin}_{sess_name}"

        thumb = compute_thumb_signature(color)
        if any(float(np.mean(np.abs(thumb - prev))) < 3.8 for prev in session_thumbs[sess_key]):
            stats["dedup_skipped"] += 1
            continue
        session_thumbs[sess_key].append(thumb)

        is_preflight = ("/preflight/" in str(npz_p).replace("\\", "/"))

        # 教师 A 提 cube & bowl (960 + 640 补碗), 教师 B 提 zucchini (960)
        raw_a960 = seg_a_960.predict(color)
        raw_a640 = seg_a_640.predict(color)
        raw_b960 = seg_b_960.predict(color)

        if is_preflight:
            # preflight 平视帧易拍到实验室蓝色推车脚或远处边缘未标全目标：
            # 仅当双教师在低阈值 0.28 下完全无任何候选框时，才收录为 100% 纯净空背景负样本！
            if raw_a960 or raw_a640 or raw_b960:
                stats["preflight_ambiguous_skipped"] += 1
                continue
            cands: list[RawDetection] = []
        else:
            cands = []
            # 若存在模糊低分目标 (0.30..min_conf) 却未过主阈值，整帧跳过防止漏标当负样本惩罚召回率
            all_raw = (
                [d for d in raw_a960 if d.class_name in ("yellow_cube", "bowl")]
                + [d for d in raw_a640 if d.class_name == "bowl"]
                + [d for d in raw_b960 if d.class_name == "zucchini"]
            )
            high_raw = [d for d in all_raw if d.confidence >= args.min_conf]
            if not high_raw and all_raw:
                stats["low_conf_uncertain_skipped"] += 1
                continue
            cands = high_raw

        verified_objs: list[dict[str, Any]] = []
        rejected_any_on_frame = False
        for det in cands:
            if not passes_chromatic_gate(color, det.mask, det.class_name):
                stats["rejected_chromatic"] += 1
                rejected_any_on_frame = True
                continue
            d3 = dfilter.measure(det, depth_m, intr)
            if d3.depth_m is None or d3.apparent_size_m is None:
                rejected_any_on_frame = True
                continue
            lo_m, hi_m = SIZE_GATES_M[det.class_name]
            if not (0.16 <= d3.depth_m <= 2.45 and lo_m <= d3.apparent_size_m <= hi_m):
                stats["rejected_3d_size"] += 1
                rejected_any_on_frame = True
                continue
            poly = mask_to_yolo_polygon(det.mask)
            if poly is None:
                continue
            score = float(det.confidence) + (0.08 if det.class_name == hint_cls else 0.0)
            verified_objs.append({
                "class_name": det.class_name,
                "class_id": NAME_TO_ID[det.class_name],
                "confidence": float(det.confidence),
                "score": score,
                "mask": det.mask,
                "poly": poly,
                "depth_m": float(d3.depth_m),
                "size_m": float(d3.apparent_size_m),
            })

        # 若俯视帧原本检出了物体但被色度/尺寸过滤后变为空帧，绝不当作空背景帧以免引入假负例
        if not is_preflight and not verified_objs and rejected_any_on_frame:
            stats["filtered_empty_skipped"] += 1
            continue

        # 同位置 Mask NMS（消除同一实例跨尺度或跨教师重叠）
        verified_objs.sort(key=lambda x: x["score"], reverse=True)
        kept: list[dict[str, Any]] = []
        for obj in verified_objs:
            if any(mask_iou(obj["mask"], k["mask"]) > 0.35 for k in kept):
                continue
            kept.append(obj)

        for k in kept:
            k.pop("mask", None)

        rec_id = hashlib.sha1(str(npz_p).encode("utf-8")).hexdigest()[:12]
        session_records[sess_key].append({
            "id": f"{sess_key}_{rec_id}",
            "npz_path": npz_p,
            "objects": kept,
            "primary_class": (kept[0]["class_name"] if kept else "background"),
        })
        if kept:
            stats["positive_frames"] += 1
            for k in kept:
                stats[f"cls_{k['class_name']}"] += 1
        else:
            stats["empty_frames"] += 1

    # 按 Session 主类别分层划分 80% Train / 20% Val（严禁同 Session 跨集泄漏）
    rng = random.Random(args.seed)
    by_dom_cls: dict[str, list[str]] = defaultdict(list)
    for skey, recs in session_records.items():
        pos_counts = Counter(o["class_name"] for r in recs for o in r["objects"])
        dom = pos_counts.most_common(1)[0][0] if pos_counts else "background"
        by_dom_cls[dom].append(skey)

    val_sessions: set[str] = set()
    for dom, skeys in by_dom_cls.items():
        skeys_sorted = sorted(skeys)
        rng.shuffle(skeys_sorted)
        if dom == "background":
            n_val = max(1, len(skeys_sorted) // 5) if len(skeys_sorted) >= 3 else 0
        else:
            n_val = max(1, round(0.20 * len(skeys_sorted))) if len(skeys_sorted) >= 2 else 0
        val_sessions.update(skeys_sorted[:n_val])

    out_root = args.out_dataset.resolve()
    if out_root.exists():
        shutil.rmtree(out_root)
    for split in ("train", "val"):
        (out_root / "images" / split).mkdir(parents=True, exist_ok=True)
        (out_root / "labels" / split).mkdir(parents=True, exist_ok=True)

    # 控制背景空帧不超过正样本帧数的 12%
    pos_total = max(1, stats["positive_frames"])
    max_bg = max(12, int(round(0.12 * pos_total)))
    bg_kept = 0

    split_Preview: dict[str, list[tuple[Path, Path]]] = {"train": [], "val": []}
    bowl_Preview: list[tuple[Path, Path]] = []
    split_counts: dict[str, Counter] = {"train": Counter(), "val": Counter()}

    for skey in sorted(session_records.keys()):
        split = "val" if skey in val_sessions else "train"
        for rec in session_records[skey]:
            objs = rec["objects"]
            if not objs:
                if bg_kept >= max_bg:
                    continue
                bg_kept += 1
            loaded = load_rgbd_pair(rec["npz_path"])
            if loaded is None:
                continue
            color, _, _ = loaded
            img_out = out_root / "images" / split / f"{rec['id']}.jpg"
            lbl_out = out_root / "labels" / split / f"{rec['id']}.txt"
            cv2.imwrite(str(img_out), color, [cv2.IMWRITE_JPEG_QUALITY, 96])
            lines = [
                f"{o['class_id']} " + " ".join(str(v) for v in o["poly"])
                for o in objs
            ]
            lbl_out.write_text("\n".join(lines) + ("\n" if lines else ""), encoding="utf-8")
            split_counts[split]["images"] += 1
            if objs:
                split_counts[split]["positive_images"] += 1
                split_Preview[split].append((img_out, lbl_out))
                if any(o["class_name"] == "bowl" for o in objs):
                    bowl_Preview.append((img_out, lbl_out))
                for o in objs:
                    split_counts[split][o["class_name"]] += 1
            else:
                split_counts[split]["background_images"] += 1

    data_yaml = {
        "path": str(out_root),
        "train": "images/train",
        "val": "images/val",
        "names": CLASS_NAMES,
    }
    (out_root / "data.yaml").write_text(yaml.safe_dump(data_yaml, sort_keys=False), encoding="utf-8")

    rng.shuffle(split_Preview["train"])
    rng.shuffle(split_Preview["val"])
    rng.shuffle(bowl_Preview)
    render_preview_grid(split_Preview["train"], out_root / "previews" / "train_preview.jpg")
    render_preview_grid(split_Preview["val"], out_root / "previews" / "val_preview.jpg")
    render_preview_grid(bowl_Preview, out_root / "previews" / "bowl_preview.jpg")

    summary = {
        "dataset_dir": str(out_root),
        "raw_candidates_scanned": len(raw_sources),
        "mining_stats": dict(stats),
        "train": dict(split_counts["train"]),
        "val": dict(split_counts["val"]),
        "train_sessions": len(session_records) - len(val_sessions),
        "val_sessions": len(val_sessions),
    }
    (out_root / "dataset_summary.json").write_text(json.dumps(summary, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(json.dumps(summary, indent=2, ensure_ascii=False), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

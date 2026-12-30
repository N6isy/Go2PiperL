#!/usr/bin/env python3
"""基于 RealSense D435i 对齐深度图的实时地平面拟合与无类别 3D 前景物体检测器。

核心设计（专为 Go2 + 40.34° 下俯前视 RGB-D 定制，纯 CPU 约 4~8ms/帧）：
1. 利用 CameraMount（已叠加实时 IMU 俯仰补偿）将降采样深度图反投影到机体坐标系 (+x前/+y左/+z上)；
2. 在每帧低矮地面候选点中做确定性 RANSAC + 最小二乘局部地平面拟合，彻底免疫机身 ±3° 俯仰微晃与瓷砖坡度；
3. 计算每个像素到当前帧真实地平面的垂直离地高度 h_plane，抠出 h_plane >= 2.5cm 的孤立凸起物；
4. 用“尺寸包围盒 + 四周落地孤立性（剔除向上延伸的桌腿/椅腿/人腿/墙面）+ 画面顶边连接拦截 +
   YOLOE 负样本框抑制”四重硬滤网，输出高精度无类别 3D 前景候选（label='unknown object'），
   交由上层走近至 0.60m 清晰视角再由 YOLOE 细看定类。
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any

import cv2
import numpy as np

UNKNOWN_OBJECT_LABEL = "unknown object"


@dataclass(frozen=True, slots=True)
class DepthForegroundConfig:
    enabled: bool = True
    stride: int = 4
    min_depth_m: float = 0.35
    max_depth_m: float = 1.35
    min_body_x_m: float = 0.28
    max_body_x_m: float = 1.30
    max_abs_body_y_m: float = 1.05
    # 地面拟合参数
    ground_init_z_min_m: float = -0.14
    ground_init_z_max_m: float = 0.09
    plane_inlier_tol_m: float = 0.016
    min_plane_nz: float = 0.965  # 与水平面夹角 <= ~15°
    min_plane_inliers: int = 240
    ransac_iters: int = 40
    # 前景物体尺寸与孤立性硬门禁（近中距 2.8cm、稍远处 3.4cm 抑制反光噪点）
    min_height_m: float = 0.028
    far_min_height_m: float = 0.034
    far_height_switch_x_m: float = 0.95
    min_median_height_m: float = 0.018
    max_height_m: float = 0.23
    tall_column_height_m: float = 0.26
    min_span_m: float = 0.032
    max_span_m: float = 0.34
    min_cluster_cells: int = 12  # stride=4 下 12 格 ≈ 原图 192 像素
    top_border_reject_px: int = 6
    neg_suppress_iou: float = 0.35
    neg_suppress_containment: float = 0.45
    default_confidence: float = 0.62


def _bbox_iou(a: tuple[int, int, int, int] | list[int], b: tuple[int, int, int, int] | list[int]) -> float:
    ix1 = max(int(a[0]), int(b[0]))
    iy1 = max(int(a[1]), int(b[1]))
    ix2 = min(int(a[2]), int(b[2]))
    iy2 = min(int(a[3]), int(b[3]))
    iw = max(0, ix2 - ix1)
    ih = max(0, iy2 - iy1)
    inter = iw * ih
    if inter <= 0:
        return 0.0
    area_a = max(1, (int(a[2]) - int(a[0])) * (int(a[3]) - int(a[1])))
    area_b = max(1, (int(b[2]) - int(b[0])) * (int(b[3]) - int(b[1])))
    return float(inter) / float(area_a + area_b - inter)


def _bbox_containment(inner: tuple[int, int, int, int] | list[int], outer: tuple[int, int, int, int] | list[int]) -> float:
    ix1 = max(int(inner[0]), int(outer[0]))
    iy1 = max(int(inner[1]), int(outer[1]))
    ix2 = min(int(inner[2]), int(outer[2]))
    iy2 = min(int(inner[3]), int(outer[3]))
    iw = max(0, ix2 - ix1)
    ih = max(0, iy2 - iy1)
    inter = iw * ih
    if inter <= 0:
        return 0.0
    area_in = max(1, (int(inner[2]) - int(inner[0])) * (int(inner[3]) - int(inner[1])))
    return float(inter) / float(area_in)


def fit_ground_plane_ransac(
    points_xyz: np.ndarray,
    *,
    inlier_tol_m: float = 0.016,
    min_nz: float = 0.965,
    min_inliers: int = 240,
    iters: int = 40,
) -> tuple[np.ndarray, float] | None:
    """在机体坐标候选地砖点云上确定性拟合真实地平面 n·p + d = 0（保证 n[2] > 0）。"""
    n_pts = int(points_xyz.shape[0])
    if n_pts < max(30, min_inliers):
        return None

    # 等距下采样至最多 2400 点做 RANSAC，确保确定性且 <2ms
    if n_pts > 2400:
        idx_sub = np.linspace(0, n_pts - 1, 2400, dtype=np.int32)
        pts = points_xyz[idx_sub]
    else:
        pts = points_xyz
    m = int(pts.shape[0])
    rng = np.random.default_rng(20261230)

    best_count = 0
    best_model: tuple[np.ndarray, float] | None = None
    for _ in range(max(10, int(iters))):
        tri = rng.choice(m, size=3, replace=False)
        p0, p1, p2 = pts[tri[0]], pts[tri[1]], pts[tri[2]]
        v1 = p1 - p0
        v2 = p2 - p0
        normal = np.cross(v1, v2)
        norm_len = float(np.linalg.norm(normal))
        if norm_len < 1e-5:
            continue
        normal = normal / norm_len
        if normal[2] < 0.0:
            normal = -normal
        if normal[2] < float(min_nz):
            continue
        d = -float(np.dot(normal, p0))
        # 地平面偏移约束：正常地面距机体原点 z=0 不超过 ±0.15m
        if abs(d) > 0.16:
            continue
        dist = np.abs(pts @ normal + d)
        cnt = int(np.count_nonzero(dist <= float(inlier_tol_m)))
        if cnt > best_count:
            best_count = cnt
            best_model = (normal, d)

    if best_model is None:
        return None

    # 全量候选点最小二乘/SVD 精修
    n0, d0 = best_model
    all_dist = np.abs(points_xyz @ n0 + d0)
    inliers = points_xyz[all_dist <= float(inlier_tol_m)]
    if int(inliers.shape[0]) < int(min_inliers):
        return None
    centroid = inliers.mean(axis=0)
    centered = inliers - centroid
    try:
        _u, _s, vt = np.linalg.svd(centered, full_matrices=False)
        n_ref = vt[-1]
    except np.linalg.LinAlgError:
        return best_model
    if n_ref[2] < 0.0:
        n_ref = -n_ref
    if n_ref[2] < float(min_nz):
        return best_model
    d_ref = -float(np.dot(n_ref, centroid))
    if abs(d_ref) > 0.16:
        return best_model
    return n_ref.astype(np.float32), float(d_ref)


def detect_depth_foreground_objects(
    depth_m: np.ndarray,
    intrinsics: Any,
    camera_mount: Any,
    *,
    cfg: DepthForegroundConfig = DepthForegroundConfig(),
    negative_boxes: list[dict[str, Any]] | None = None,
) -> tuple[list[dict[str, Any]], dict[str, Any]]:
    """从单帧对齐深度图中实时拟合地平面并提取地面孤立前景物体候选。

    返回 (proposals, diag)：
      - proposals: 与 front_yoloe_detector.py 兼容的检测字典列表（label='unknown object', source='depth_geom'）；
      - diag: 地平面拟合诊断信息（plane_fitted, plane_normal, plane_d, raw_clusters）。
    """
    diag: dict[str, Any] = {"plane_fitted": False, "raw_clusters": 0}
    if not cfg.enabled or depth_m is None or getattr(depth_m, "ndim", 0) != 2:
        return [], diag

    h_img, w_img = int(depth_m.shape[0]), int(depth_m.shape[1])
    if h_img < 32 or w_img < 32:
        return [], diag

    fx = float(getattr(intrinsics, "fx", 0.0) or 0.0)
    fy = float(getattr(intrinsics, "fy", 0.0) or 0.0)
    cx = float(getattr(intrinsics, "cx", w_img * 0.5))
    cy = float(getattr(intrinsics, "cy", h_img * 0.5))
    if fx <= 1.0 or fy <= 1.0:
        return [], diag

    s = max(1, int(cfg.stride))
    z_sub = np.asarray(depth_m[::s, ::s], dtype=np.float32)
    hs, ws = int(z_sub.shape[0]), int(z_sub.shape[1])

    valid_d = np.isfinite(z_sub) & (z_sub >= float(cfg.min_depth_m)) & (z_sub <= float(cfg.max_depth_m))
    if int(np.count_nonzero(valid_d)) < 120:
        return [], diag

    us = (np.arange(ws, dtype=np.float32) * s)[None, :]
    vs = (np.arange(hs, dtype=np.float32) * s)[:, None]

    x_right = (us - cx) * (z_sub / fx)
    y_down = (vs - cy) * (z_sub / fy)

    pitch_rad = math.radians(float(getattr(camera_mount, "pitch_down_deg", 40.34)))
    cos_p = float(math.cos(pitch_rad))
    sin_p = float(math.sin(pitch_rad))
    fwd_off = float(getattr(camera_mount, "forward_offset_m", 0.179))
    lat_off = float(getattr(camera_mount, "lateral_offset_m", -0.009))
    cam_h = float(getattr(camera_mount, "height_m", 0.399))

    bx = fwd_off + (z_sub * cos_p - y_down * sin_p)
    by = lat_off - x_right
    bz = cam_h - (z_sub * sin_p + y_down * cos_p)

    roi_valid = (
        valid_d
        & (bx >= float(cfg.min_body_x_m))
        & (bx <= float(cfg.max_body_x_m))
        & (np.abs(by) <= float(cfg.max_abs_body_y_m))
    )
    if int(np.count_nonzero(roi_valid)) < 120:
        return [], diag

    ground_cand_mask = (
        roi_valid
        & (bz >= float(cfg.ground_init_z_min_m))
        & (bz <= float(cfg.ground_init_z_max_m))
    )
    g_pts = np.stack((bx[ground_cand_mask], by[ground_cand_mask], bz[ground_cand_mask]), axis=1)
    plane = fit_ground_plane_ransac(
        g_pts,
        inlier_tol_m=cfg.plane_inlier_tol_m,
        min_nz=cfg.min_plane_nz,
        min_inliers=cfg.min_plane_inliers,
        iters=cfg.ransac_iters,
    )
    if plane is None:
        # 未能拟合出可靠地平面时（如贴障或大幅晃动），保守不输出深度前景候选，交由 YOLOE 语义通道处理
        return [], diag
    normal, d_plane = plane
    h_plane = bx * float(normal[0]) + by * float(normal[1]) + bz * float(normal[2]) + float(d_plane)
    diag["plane_fitted"] = True
    diag["plane_normal"] = [round(float(v), 4) for v in normal]
    diag["plane_d"] = round(float(d_plane), 4)

    # 1) 提取前景凸起区（保留到 tall_column_height_m 以上用于判断是否是向上延伸的桌腿/家具）
    fg_mask = roi_valid & (h_plane >= float(cfg.min_height_m)) & (h_plane <= float(cfg.tall_column_height_m) + 0.12)
    tall_mask = roi_valid & (h_plane > float(cfg.tall_column_height_m))

    fg_u8 = fg_mask.astype(np.uint8) * 255
    kernel_open = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
    fg_u8 = cv2.morphologyEx(fg_u8, cv2.MORPH_OPEN, kernel_open)
    kernel_close = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
    fg_u8 = cv2.morphologyEx(fg_u8, cv2.MORPH_CLOSE, kernel_close)

    # 轻度膨胀高柱区（桌腿/人腿/墙面），凡是与高柱相连的前景块直接剔除
    tall_u8 = cv2.dilate(tall_mask.astype(np.uint8) * 255, kernel_close, iterations=2)

    num_labels, labels, stats, _centroids = cv2.connectedComponentsWithStats(fg_u8, connectivity=8)
    diag["raw_clusters"] = max(0, int(num_labels) - 1)
    neg_list = negative_boxes or []

    proposals: list[dict[str, Any]] = []
    for cid in range(1, num_labels):
        area_cells = int(stats[cid, cv2.CC_STAT_AREA])
        if area_cells < int(cfg.min_cluster_cells):
            continue
        comp_mask = (labels == cid) & roi_valid
        valid_cells = int(np.count_nonzero(comp_mask))
        if valid_cells < int(cfg.min_cluster_cells):
            continue

        # 排除与高大柱体（桌腿/椅腿/人腿/墙壁）相连的前景块
        if int(np.count_nonzero(comp_mask & (tall_u8 > 0))) >= max(3, int(0.06 * valid_cells)):
            continue

        x1_s = int(stats[cid, cv2.CC_STAT_LEFT])
        y1_s = int(stats[cid, cv2.CC_STAT_TOP])
        w_s = int(stats[cid, cv2.CC_STAT_WIDTH])
        h_s = int(stats[cid, cv2.CC_STAT_HEIGHT])

        x1 = max(0, x1_s * s)
        y1 = max(0, y1_s * s)
        x2 = min(w_img, (x1_s + w_s) * s)
        y2 = min(h_img, (y1_s + h_s) * s)

        c_bx = bx[comp_mask]
        c_by = by[comp_mask]
        c_d = z_sub[comp_mask]
        med_bx = float(np.median(c_bx))

        c_h = h_plane[comp_mask]
        h_p92 = float(np.percentile(c_h, 92))
        eff_min_h = float(cfg.far_min_height_m) if med_bx > float(cfg.far_height_switch_x_m) else float(cfg.min_height_m)
        if h_p92 < eff_min_h or h_p92 > float(cfg.max_height_m):
            continue

        # 贴近画幅顶边的高物体（大概率是截断的桌沿/椅背），拦截
        if y1 <= int(cfg.top_border_reject_px) and h_p92 >= 0.08:
            continue

        bx_lo, bx_hi = float(np.percentile(c_bx, 5)), float(np.percentile(c_bx, 95))
        by_lo, by_hi = float(np.percentile(c_by, 5)), float(np.percentile(c_by, 95))
        span_x = max(0.0, bx_hi - bx_lo)
        span_y = max(0.0, by_hi - by_lo)
        est_span = max(span_x, span_y)
        if est_span < float(cfg.min_span_m) or est_span > float(cfg.max_span_m):
            continue

        # 主体中位高度门禁：排除瓷砖反光波纹或极薄噪点毛刺
        h_med = float(np.median(c_h))
        if h_med < float(cfg.min_median_height_m):
            continue

        bbox = [int(x1), int(y1), int(x2), int(y2)]

        # 负样本框抑制（鞋子、电线、桌椅腿、黄篮等）
        suppressed_by_neg = False
        for nb in neg_list:
            nbox = nb.get("bbox_xyxy")
            if not isinstance(nbox, (list, tuple)) or len(nbox) != 4:
                continue
            iou = _bbox_iou(bbox, nbox)
            cont = _bbox_containment(bbox, nbox)
            if iou >= float(cfg.neg_suppress_iou) or cont >= float(cfg.neg_suppress_containment):
                suppressed_by_neg = True
                break
        if suppressed_by_neg:
            continue

        med_by = float(np.median(c_by))
        med_d = float(np.median(c_d))
        # 与 DepthFilter 符号约定严格一致：目标在画面右侧 (+X_right / -body_y) -> bearing_deg > 0
        med_x_right = float(np.median(x_right[comp_mask]))
        bearing_deg = math.degrees(math.atan2(med_x_right, max(med_d, 0.05)))

        # 置信度按地平面拟合状态与像素支撑度平滑标定（0.52 ~ 0.78）
        base_conf = float(cfg.default_confidence) if diag["plane_fitted"] else float(cfg.default_confidence) - 0.08
        support_bonus = min(0.14, max(0.0, (valid_cells - cfg.min_cluster_cells) / 140.0) * 0.14)
        conf = round(max(0.45, min(0.78, base_conf + support_bonus)), 4)

        proposals.append(
            {
                "label": UNKNOWN_OBJECT_LABEL,
                "confidence": conf,
                "body_xyz": [round(med_bx, 4), round(med_by, 4), round(h_p92, 4)],
                "body_x": round(med_bx, 4),
                "body_y": round(med_by, 4),
                "body_z": round(h_p92, 4),
                "bearing_deg": round(float(bearing_deg), 3),
                "depth_m": round(med_d, 4),
                "mask_pixels": int(valid_cells * s * s),
                "bbox_xyxy": bbox,
                "est_height_m": round(h_p92, 4),
                "est_span_m": round(est_span, 4),
                "source": "depth_geom",
            }
        )

    proposals.sort(key=lambda item: (float(item["body_x"]), -float(item["confidence"])))
    return proposals, diag


def merge_semantic_and_depth_detections(
    semantic_dets: list[dict[str, Any]],
    depth_proposals: list[dict[str, Any]],
    *,
    match_radius_m: float = 0.18,
    match_iou: float = 0.25,
) -> list[dict[str, Any]]:
    """合并 YOLOE 语义检出与深度前景候选：已重叠的保留语义标签并打上 depth_verified，未重叠的保留为 unknown object。"""
    merged: list[dict[str, Any]] = []
    for sd in semantic_dets:
        item = dict(sd)
        item.setdefault("source", "yoloe")
        item["depth_verified"] = False
        merged.append(item)

    for dp in depth_proposals:
        dbx, dby = float(dp["body_x"]), float(dp["body_y"])
        dbox = dp["bbox_xyxy"]
        matched_idx = None
        best_dist = float(match_radius_m)
        for idx, sd in enumerate(merged):
            dist = math.hypot(float(sd["body_x"]) - dbx, float(sd["body_y"]) - dby)
            iou = _bbox_iou(dbox, sd["bbox_xyxy"])
            if dist <= best_dist or iou >= float(match_iou):
                best_dist = min(best_dist, dist)
                matched_idx = idx
        if matched_idx is not None:
            merged[matched_idx]["depth_verified"] = True
            # 若远距语义置信度偏低但深度几何高度/坐标更稳，仅标注深度几何已佐证，保持语义标签
        else:
            merged.append(dict(dp))

    merged.sort(key=lambda x: (float(x["body_x"]), -float(x["confidence"])))
    return merged

"""从单帧 RGB-D 与实例分割掩膜提取 piper_l_base 下的干净局部 3D 点云与支撑平面。

完全基于 numpy + scipy + cv2（零外部点云库依赖，100% 兼容板端容器原生运行）。
"""
from __future__ import annotations

import math
from typing import Any
import cv2
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from piper_l_task.geometry import rotation_from_up, transform
from piper_l_task.model import PiperLModel
from .models import LocalPointCloudScene


class DepthInsufficientError(RuntimeError):
    """掩码内原始有效深度占比过低时触发的 Fail-Closed 拒抓异常。"""


def inpaint_depth_in_mask(
    depth_m: np.ndarray,
    object_mask: np.ndarray,
    *,
    min_valid_ratio: float = 0.35,
    min_depth_m: float = 0.16,
    max_depth_m: float = 1.35,
    iterations: int = 2,
) -> tuple[np.ndarray, float]:
    """针对半透明/反光物体的掩码内部轻度深度补洞。

    仅在 RGB 掩码腐蚀 2px 后的内部区域统计有效深度占比并用 5x5 局部有效邻域中值补洞；
    若原始有效深度占比 < min_valid_ratio（默认 0.35），直接 Fail-Closed 抛出 DEPTH_INSUFFICIENT。
    """
    depth_out = np.asarray(depth_m, dtype=np.float32).copy()
    mask_u8 = (np.asarray(object_mask) > 0).astype(np.uint8)
    erode_k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    interior = cv2.erode(mask_u8, erode_k, iterations=1) > 0
    if int(interior.sum()) < 20:
        interior = mask_u8 > 0

    interior_count = int(interior.sum())
    if interior_count == 0:
        raise DepthInsufficientError("DEPTH_INSUFFICIENT: 目标掩码为空")

    valid_raw = interior & np.isfinite(depth_out) & (depth_out >= min_depth_m) & (depth_out <= max_depth_m)
    raw_valid_ratio = float(valid_raw.sum()) / float(interior_count)
    if raw_valid_ratio < float(min_valid_ratio):
        raise DepthInsufficientError(
            f"DEPTH_INSUFFICIENT: 掩码内有效深度占比仅 {raw_valid_ratio:.2f} < {min_valid_ratio:.2f}，拒绝盲抓"
        )

    h, w = depth_out.shape
    for _ in range(max(1, int(iterations))):
        valid_cur = interior & np.isfinite(depth_out) & (depth_out >= min_depth_m) & (depth_out <= max_depth_m)
        holes = interior & (~valid_cur)
        ys, xs = np.nonzero(holes)
        if ys.size == 0:
            break
        filled = depth_out.copy()
        filled_any = False
        for y, x in zip(ys.tolist(), xs.tolist()):
            y0, y1 = max(0, y - 2), min(h, y + 3)
            x0, x1 = max(0, x - 2), min(w, x + 3)
            patch_v = valid_cur[y0:y1, x0:x1]
            if int(patch_v.sum()) >= 3:
                filled[y, x] = float(np.median(depth_out[y0:y1, x0:x1][patch_v]))
                filled_any = True
        depth_out = filled
        if not filled_any:
            break

    return depth_out, raw_valid_ratio


def compute_grounded_collision_box(
    scene: LocalPointCloudScene,
    *,
    min_height_m: float = 0.015,
    max_height_m: float = 0.22,
    xy_pad_m: float = 0.004,
) -> dict[str, Any]:
    """基于顶视点云拟合支撑面 2D 最小外接矩形并向下拉伸至支撑地面，生成接地实体碰撞盒。"""
    pts = np.asarray(scene.object_points_base, dtype=np.float64)
    pn = np.asarray(scene.support_plane_normal, dtype=np.float64)
    pn = pn / np.linalg.norm(pn)
    pd = float(scene.support_plane_offset)

    # 支撑平面局部正交基 (u, v, pn)
    r_plane = rotation_from_up(pn)
    u_axis = r_plane[:, 0]
    v_axis = r_plane[:, 1]

    uv = np.column_stack((pts @ u_axis, pts @ v_axis)).astype(np.float32)
    rect = cv2.minAreaRect(uv)
    (cu, cv_c), (rw, rh), angle_deg = rect
    lx = max(0.015, float(rw) + 2.0 * float(xy_pad_m))
    ly = max(0.015, float(rh) + 2.0 * float(xy_pad_m))
    yaw = math.radians(float(angle_deg))

    heights = pts @ pn + pd
    z_top = float(np.clip(float(np.percentile(heights, 98)), float(min_height_m), float(max_height_m)))

    # 盒底紧贴支撑平面 (height=0)，盒心位于高度 z_top / 2
    box_u = math.cos(yaw) * u_axis + math.sin(yaw) * v_axis
    box_v = -math.sin(yaw) * u_axis + math.cos(yaw) * v_axis
    r_box = np.column_stack((box_u, box_v, pn))
    quat_xyzw = Rotation.from_matrix(r_box).as_quat()

    # 平面上过原点的点 p_plane 满足 p_plane · pn + pd = 0 -> (-pd) * pn
    center_base = float(cu) * u_axis + float(cv_c) * v_axis + (0.5 * z_top - pd) * pn
    return {
        "frame_id": "base_link",
        "center_base": [round(float(v), 5) for v in center_base],
        "quat_xyzw": [round(float(v), 6) for v in quat_xyzw],
        "dimensions_m": [round(lx, 4), round(ly, 4), round(z_top, 4)],
        "yaw_rad": round(yaw, 4),
    }


def compute_base_from_camera(
    sample: dict[str, Any],
    metadata: dict[str, Any],
    hand_eye: dict[str, Any],
    *,
    strict_stationary_check: bool = True,
) -> np.ndarray:
    """利用官方 PiPER-L URDF FK + 手眼标定计算 base_from_camera_optical（4x4）。"""
    if strict_stationary_check:
        from piper_l_task.tabletop import camera_transform
        return transform(camera_transform(sample, metadata, hand_eye))
    model = PiperLModel(flange_from_tcp=np.eye(4))
    flange = model.fk(sample["joints_rad"])
    return transform(flange @ transform(hand_eye["flange_from_camera_optical"]))


def _backproject(
    depth_m: np.ndarray,
    intrinsics: dict[str, Any],
    base_from_camera: np.ndarray,
    mask: np.ndarray,
    *,
    stride: int = 1,
    min_depth_m: float = 0.16,
    max_depth_m: float = 1.35,
) -> np.ndarray:
    valid = np.isfinite(depth_m) & (depth_m >= min_depth_m) & (depth_m <= max_depth_m) & mask
    if stride > 1:
        grid = np.zeros_like(valid, dtype=bool)
        grid[::stride, ::stride] = True
        valid &= grid
    vs, us = np.nonzero(valid)
    if vs.size == 0:
        return np.empty((0, 3), dtype=np.float64)
    z = depth_m[vs, us].astype(np.float64)
    fx = float(intrinsics["fx"])
    fy = float(intrinsics["fy"])
    cx = float(intrinsics["cx"])
    cy = float(intrinsics["cy"])
    pc = np.column_stack(((us.astype(np.float64) - cx) * z / fx, (vs.astype(np.float64) - cy) * z / fy, z))
    t = transform(base_from_camera)
    return pc @ t[:3, :3].T + t[:3, 3]


def _fit_support_plane_ransac(
    points: np.ndarray,
    *,
    gravity_up: tuple[float, float, float] = (0.0, 0.0, 1.0),
    distance_threshold_m: float = 0.006,
    normal_tolerance_deg: float = 12.0,
    iterations: int = 180,
    seed: int = 42,
) -> tuple[np.ndarray, float]:
    """轻量确定性 RANSAC 支撑地面平面拟合（确保法向朝上，返回 n, d 满足 n·p + d = 0）。"""
    if len(points) < 60:
        raise ValueError(f"支撑平面有效背景点不足: {len(points)}")
    g = np.asarray(gravity_up, dtype=np.float64)
    g /= np.linalg.norm(g)
    min_cos = math.cos(math.radians(normal_tolerance_deg))
    rng = np.random.default_rng(seed)

    # 先基于高度分位数做粗滤波，去除可能闯入画面的高处狗头/夹爪/桌腿点
    proj_g = points @ g
    lo_z = float(np.percentile(proj_g, 5))
    hi_z = float(np.percentile(proj_g, 75)) + 0.03
    cand = points[(proj_g >= lo_z - 0.015) & (proj_g <= hi_z)]
    if len(cand) < 50:
        cand = points

    best_inliers = None
    best_count = -1
    n_pts = len(cand)
    for _ in range(iterations):
        idx = rng.choice(n_pts, size=3, replace=False)
        p0, p1, p2 = cand[idx[0]], cand[idx[1]], cand[idx[2]]
        n = np.cross(p1 - p0, p2 - p0)
        norm = float(np.linalg.norm(n))
        if norm < 1e-7:
            continue
        n /= norm
        if float(np.dot(n, g)) < 0.0:
            n = -n
        if float(np.dot(n, g)) < min_cos:
            continue
        d = -float(np.dot(n, p0))
        dist = np.abs(cand @ n + d)
        inliers = dist <= distance_threshold_m
        cnt = int(inliers.sum())
        if cnt > best_count:
            best_count = cnt
            best_inliers = inliers

    if best_inliers is None or best_count < 30:
        # 兜底使用水平面过低分位高度
        z0 = float(np.percentile(points @ g, 20))
        return g.copy(), -z0

    pts_in = cand[best_inliers]
    centroid = pts_in.mean(axis=0)
    _, _, vh = np.linalg.svd(pts_in - centroid, full_matrices=False)
    n_ref = vh[-1]
    if float(np.dot(n_ref, g)) < 0.0:
        n_ref = -n_ref
    if float(np.dot(n_ref, g)) < min_cos:
        n_ref = g.copy()
    else:
        n_ref = n_ref / np.linalg.norm(n_ref)
    d_ref = -float(np.dot(n_ref, centroid))
    return n_ref, d_ref


def _voxel_downsample(points: np.ndarray, voxel_size_m: float = 0.0035) -> np.ndarray:
    if len(points) <= 120:
        return points
    keys = np.floor(points / voxel_size_m).astype(np.int64)
    _, uniq_idx = np.unique(keys, axis=0, return_index=True)
    return points[np.sort(uniq_idx)]


def _estimate_oriented_normals(
    points: np.ndarray,
    camera_origin: np.ndarray,
    k_neighbors: int = 16,
) -> np.ndarray:
    """基于 cKDTree 局部协方差 PCA 的快速表面法向估计，统一朝向相机光心。"""
    n_pts = len(points)
    if n_pts < 6:
        normals = np.tile(np.array([0.0, 0.0, 1.0]), (n_pts, 1))
        return normals
    k = min(k_neighbors, n_pts)
    tree = cKDTree(points)
    _, nn_idx = tree.query(points, k=k)
    neighbors = points[nn_idx]  # (N, k, 3)
    centered = neighbors - neighbors.mean(axis=1, keepdims=True)
    cov = np.einsum("nki,nkj->nij", centered, centered) / max(k - 1, 1)
    _, eigvecs = np.linalg.eigh(cov)
    normals = eigvecs[:, :, 0]  # 最小特征值对应法向
    to_cam = camera_origin[None, :] - points
    flip = np.sum(normals * to_cam, axis=1) < 0.0
    normals[flip] *= -1.0
    norms = np.linalg.norm(normals, axis=1, keepdims=True)
    normals /= np.maximum(norms, 1e-12)
    return normals


def extract_local_scene_from_rgbd(
    depth_m: np.ndarray,
    intrinsics: dict[str, Any],
    base_from_camera: np.ndarray,
    object_mask: np.ndarray,
    *,
    class_hint: str = "unknown",
    voxel_size_m: float = 0.0035,
    min_above_plane_m: float = 0.004,
    max_above_plane_m: float = 0.30,
    enable_depth_inpaint: bool = False,
    min_mask_depth_valid_ratio: float = 0.35,
) -> LocalPointCloudScene:
    """提取目标局部净化点云、表面法向与支撑平面。"""
    depth_m = np.asarray(depth_m, dtype=np.float32)
    mask_u8 = (np.asarray(object_mask) > 0).astype(np.uint8)
    if mask_u8.shape != depth_m.shape:
        raise ValueError(f"掩膜尺寸 {mask_u8.shape} 与深度图 {depth_m.shape} 不一致")
    if int(mask_u8.sum()) < 40:
        raise ValueError("目标掩膜有效像素过少，无法构建 3D 点云")
    if enable_depth_inpaint:
        depth_m, _ = inpaint_depth_in_mask(
            depth_m,
            mask_u8 > 0,
            min_valid_ratio=min_mask_depth_valid_ratio,
        )

    # 1. 在目标外围环形区域（外扩 18..140 px）反投影背景支撑地面点，避免把远处狗头/桌沿混入
    ys, xs = np.nonzero(mask_u8)
    h_img, w_img = mask_u8.shape
    pad = 140
    y0, y1 = max(0, int(ys.min()) - pad), min(h_img, int(ys.max()) + pad)
    x0, x1 = max(0, int(xs.min()) - pad), min(w_img, int(xs.max()) + pad)
    roi_mask = np.zeros_like(mask_u8, dtype=bool)
    roi_mask[y0:y1, x0:x1] = True

    dilate_k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (29, 29))
    excluded = cv2.dilate(mask_u8, dilate_k) > 0
    support_mask = roi_mask & (~excluded)
    support_pts = _backproject(depth_m, intrinsics, base_from_camera, support_mask, stride=4)
    if len(support_pts) < 100:
        # 放宽到全图非目标区域
        support_pts = _backproject(depth_m, intrinsics, base_from_camera, ~excluded, stride=6)
    plane_n, plane_d = _fit_support_plane_ransac(support_pts)

    # 2. 轻微腐蚀目标掩膜（防止深度图边缘混入背景地板飞点），若小目标腐蚀后太少则保留原掩膜
    erode_k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    eroded = cv2.erode(mask_u8, erode_k) > 0
    obj_mask_use = eroded if int(eroded.sum()) >= max(50, int(0.45 * mask_u8.sum())) else (mask_u8 > 0)

    obj_pts = _backproject(depth_m, intrinsics, base_from_camera, obj_mask_use, stride=1)
    if len(obj_pts) < 40:
        raise ValueError(f"目标掩膜内有效深度点不足: {len(obj_pts)}")

    # 3. 过滤地板泄漏点与异常高飞点
    heights = obj_pts @ plane_n + plane_d
    above = (heights >= min_above_plane_m) & (heights <= max_above_plane_m)
    if int(above.sum()) < 30:
        # 极薄物体放宽至 2mm
        above = (heights >= 0.002) & (heights <= max_above_plane_m)
    obj_pts = obj_pts[above]
    if len(obj_pts) < 30:
        raise ValueError(f"滤除支撑地面后目标有效点不足: {len(obj_pts)}")

    # 4. 体素下采样 + 统计离群点去除 (SOR)
    obj_pts = _voxel_downsample(obj_pts, voxel_size_m=voxel_size_m)
    if len(obj_pts) > 1800:
        rng = np.random.default_rng(7)
        sel = rng.choice(len(obj_pts), size=1800, replace=False)
        obj_pts = obj_pts[sel]

    if len(obj_pts) >= 24:
        tree = cKDTree(obj_pts)
        dists, _ = tree.query(obj_pts, k=min(12, len(obj_pts)))
        mean_d = dists[:, 1:].mean(axis=1)
        thresh = float(mean_d.mean() + 2.0 * mean_d.std())
        keep_sor = mean_d <= max(thresh, voxel_size_m * 3.5)
        if int(keep_sor.sum()) >= 30:
            obj_pts = obj_pts[keep_sor]

    # 5. 仅保留支撑面水平投影最大连通簇（剔除远处分离的背景噪点，同时保留高杯口与低杯底同属一体）
    if len(obj_pts) >= 40:
        _ref_c = np.array([1.0, 0.0, 0.0]) if abs(float(plane_n[0])) <= 0.9 else np.array([0.0, 1.0, 0.0])
        _u_c = _ref_c - float(np.dot(_ref_c, plane_n)) * plane_n
        _u_c /= np.linalg.norm(_u_c)
        _v_c = np.cross(plane_n, _u_c)
        uv_cluster = np.column_stack((obj_pts @ _u_c, obj_pts @ _v_c))
        tree = cKDTree(uv_cluster)
        pairs = tree.query_pairs(r=0.025)
        parent = list(range(len(obj_pts)))

        def find(i: int) -> int:
            while parent[i] != i:
                parent[i] = parent[parent[i]]
                i = parent[i]
            return i

        for a, b in pairs:
            ra, rb = find(a), find(b)
            if ra != rb:
                parent[ra] = rb
        clusters: dict[int, list[int]] = {}
        for i in range(len(obj_pts)):
            clusters.setdefault(find(i), []).append(i)
        largest_idx = max(clusters.values(), key=len)
        if len(largest_idx) >= 25:
            obj_pts = obj_pts[largest_idx]

    cam_origin = transform(base_from_camera)[:3, 3].copy()
    normals = _estimate_oriented_normals(obj_pts, cam_origin, k_neighbors=16)

    heights_clean = obj_pts @ plane_n + plane_d
    obj_height = float(np.percentile(heights_clean, 96))
    centroid = obj_pts.mean(axis=0)

    # 计算水平投影主轴/次轴真实跨度（仅作几何尺度参考，不硬编码类别）
    ref_x = np.array([1.0, 0.0, 0.0])
    if abs(float(np.dot(ref_x, plane_n))) > 0.9:
        ref_x = np.array([0.0, 1.0, 0.0])
    u_axis = ref_x - float(np.dot(ref_x, plane_n)) * plane_n
    u_axis /= np.linalg.norm(u_axis)
    v_axis = np.cross(plane_n, u_axis)
    rel = obj_pts - centroid
    uv = np.column_stack((rel @ u_axis, rel @ v_axis))
    cov_uv = np.cov(uv.T) if len(uv) > 2 else np.eye(2)
    eigvals, eigvecs = np.linalg.eigh(cov_uv)
    uv_rot = uv @ eigvecs
    span_minor = float(np.percentile(uv_rot[:, 0], 98) - np.percentile(uv_rot[:, 0], 2))
    span_major = float(np.percentile(uv_rot[:, 1], 98) - np.percentile(uv_rot[:, 1], 2))

    return LocalPointCloudScene(
        object_points_base=obj_pts,
        object_normals_base=normals,
        support_plane_normal=plane_n,
        support_plane_offset=plane_d,
        base_from_camera=transform(base_from_camera),
        camera_origin_base=cam_origin,
        object_centroid_base=centroid,
        object_height_m=obj_height,
        object_xy_span_m=(max(span_major, span_minor), min(span_major, span_minor)),
        class_hint=class_hint,
    )

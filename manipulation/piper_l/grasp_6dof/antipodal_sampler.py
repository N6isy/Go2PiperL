"""无类别硬编码的通用 3D 点云 6-DoF 抓取位姿生成器（实心对跖力闭合 + 薄壁轮廓边缘抓取）。

纯 numpy + scipy 实现（零 C++ 编译、板端容器原生秒级运行），严格遵守 PiPER-L TCP 约定：
  +Y 轴 = 夹爪两指闭合轴
  +Z 轴 = 夹爪接近轴（沿接近方向指向物体/支撑面）
  +X 轴 = Y × Z（右手系）
"""
from __future__ import annotations

import math
from typing import Any
import cv2
import numpy as np

from .neural_backend import BaseGrasp6DoFGenerator
from .models import GraspCandidate6DoF, LocalPointCloudScene


class ObjectTooWideError(RuntimeError):
    """实心物体短边宽度超出夹爪安全包络上限（> 78mm）时的 Fail-Closed 拒抓异常。"""


def detect_hollow_rim_topology(
    scene: LocalPointCloudScene,
    u_axis: np.ndarray,
    v_axis: np.ndarray,
    *,
    grid_res_m: float = 0.002,
    top_slice_m: float = 0.018,
    min_equiv_diam_m: float = 0.050,
    min_center_void_ratio: float = 0.65,
    min_ring_sectors: int = 6,
) -> dict[str, Any]:
    """第一步拓扑判别：取物体顶部 15~20mm 切片投影到支撑面 2D 栅格，检测中空环状容器（碗/纸杯等）。"""
    pts = scene.object_points_base
    pn = scene.support_plane_normal
    pd = scene.support_plane_offset
    heights = pts @ pn + pd
    h_top = float(scene.object_height_m)
    if h_top < 0.018 or len(pts) < 25:
        return {"is_hollow_rim": False, "reason": "too_short_or_sparse"}

    slice_h = min(float(top_slice_m), max(0.012, 0.35 * h_top))
    top_pts = pts[heights >= (h_top - slice_h)]
    if len(top_pts) < 20:
        return {"is_hollow_rim": False, "reason": "top_slice_sparse"}

    uv = np.column_stack((top_pts @ u_axis, top_pts @ v_axis))
    u_min, v_min = uv.min(axis=0)
    u_max, v_max = uv.max(axis=0)
    gw = int(math.ceil((u_max - u_min) / grid_res_m)) + 5
    gh = int(math.ceil((v_max - v_min) / grid_res_m)) + 5
    if gw < 8 or gh < 8 or gw > 400 or gh > 400:
        return {"is_hollow_rim": False, "reason": "grid_out_of_range"}

    grid = np.zeros((gh, gw), dtype=np.uint8)
    ix = np.clip(np.round((uv[:, 0] - u_min) / grid_res_m).astype(int) + 2, 0, gw - 1)
    iy = np.clip(np.round((uv[:, 1] - v_min) / grid_res_m).astype(int) + 2, 0, gh - 1)
    grid[iy, ix] = 255
    # 轻微闭运算弥合单像素采样稀疏缝隙
    grid_occ = cv2.dilate(grid, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))) > 0

    hull = cv2.convexHull(np.column_stack((ix, iy)).astype(np.int32))
    hull_area_px = float(cv2.contourArea(hull))
    hull_area_m2 = hull_area_px * (grid_res_m ** 2)
    equiv_diam_m = 2.0 * math.sqrt(max(hull_area_m2, 0.0) / math.pi)
    # 同步估算全物体水平轮廓中心与等效半径，用于高容器斜视自遮挡时的 3D 深空腔判别
    uv_all = np.column_stack((pts @ u_axis, pts @ v_axis))
    cu_all = 0.5 * (float(np.percentile(uv_all[:, 0], 2)) + float(np.percentile(uv_all[:, 0], 98)))
    cv_all = 0.5 * (float(np.percentile(uv_all[:, 1], 2)) + float(np.percentile(uv_all[:, 1], 98)))
    r_all = 0.5 * min(
        float(np.percentile(uv_all[:, 0], 98) - np.percentile(uv_all[:, 0], 2)),
        float(np.percentile(uv_all[:, 1], 98) - np.percentile(uv_all[:, 1], 2)),
    )
    if max(equiv_diam_m, 2.0 * r_all) < min_equiv_diam_m:
        return {
            "is_hollow_rim": False,
            "equiv_diam_m": round(equiv_diam_m, 4),
            "reason": "equiv_diam_too_small",
        }

    # 用凸包中心估算环中心与等效半径
    cu = 0.5 * (float(np.percentile(uv[:, 0], 2)) + float(np.percentile(uv[:, 0], 98)))
    cv_c = 0.5 * (float(np.percentile(uv[:, 1], 2)) + float(np.percentile(uv[:, 1], 98)))
    r_eq = 0.5 * max(equiv_diam_m, 1e-4)

    # 在 2D 栅格上评估中心区 (r <= 0.45 * r_eq) 空洞占比
    yy, xx = np.mgrid[0:gh, 0:gw]
    pu = (xx - 2) * grid_res_m + u_min
    pv = (yy - 2) * grid_res_m + v_min
    dist_grid = np.hypot(pu - cu, pv - cv_c)
    center_disk = dist_grid <= (0.45 * r_eq)
    center_total = int(center_disk.sum())
    center_occ = int((center_disk & grid_occ).sum())
    center_void_ratio = 1.0 - (center_occ / max(center_total, 1))

    # 8 个 45° 扇区环带覆盖完整度
    rel_u = uv[:, 0] - cu
    rel_v = uv[:, 1] - cv_c
    radii = np.hypot(rel_u, rel_v)
    angles = np.arctan2(rel_v, rel_u)
    in_ring = (radii >= 0.52 * r_eq) & (radii <= 1.30 * r_eq)
    ring_sectors = 0
    for s in range(8):
        lo = -math.pi + s * (math.pi / 4.0)
        hi = lo + (math.pi / 4.0)
        if int((in_ring & (angles >= lo) & (angles < hi)).sum()) >= 2:
            ring_sectors += 1

    # 高容器斜视深空腔判别（应对立式马克杯/高杯粗观察远侧杯沿自遮挡）
    rel_all = uv_all - np.array([cu_all, cv_all])
    in_ctr_all = np.hypot(rel_all[:, 0], rel_all[:, 1]) <= (0.45 * max(r_all, 1e-4))
    ctr_low_ratio = (
        float((heights[in_ctr_all] < 0.50 * h_top).mean())
        if int(in_ctr_all.sum()) >= 8
        else 0.0
    )
    rel_top_all = uv - np.array([cu_all, cv_all])
    rad_top_all = np.hypot(rel_top_all[:, 0], rel_top_all[:, 1])
    ang_top_all = np.arctan2(rel_top_all[:, 1], rel_top_all[:, 0])
    in_ring_all = (rad_top_all >= 0.45 * max(r_all, 1e-4)) & (rad_top_all <= 1.40 * max(r_all, 1e-4))
    ring_sectors_all = 0
    for s in range(8):
        lo = -math.pi + s * (math.pi / 4.0)
        hi = lo + (math.pi / 4.0)
        if int((in_ring_all & (ang_top_all >= lo) & (ang_top_all < hi)).sum()) >= 2:
            ring_sectors_all += 1

    is_deep_hollow_oblique = (
        h_top >= 0.045
        and equiv_diam_m >= 0.035
        and (2.0 * r_all) >= min_equiv_diam_m
        and center_void_ratio >= max(0.75, min_center_void_ratio)
        and ctr_low_ratio >= 0.65
        and max(ring_sectors, ring_sectors_all) >= 3
    )

    # 薄壁容器单弧深度缺失泛化判据（如薄壁杯/碗俯斜视仅一侧口沿或把手带回有效深度，但中心杯底完整低凹）
    top_center_ratio_all = float((rad_top_all < 0.45 * max(r_all, 1e-4)).mean()) if len(rad_top_all) > 0 else 1.0
    top_outer_ratio_all = (
        float(((rad_top_all >= 0.45 * max(r_all, 1e-4)) & (rad_top_all <= 1.55 * max(r_all, 1e-4))).mean())
        if len(rad_top_all) > 0
        else 0.0
    )
    is_partial_arc_deep_cavity = (
        h_top >= 0.045
        and (2.0 * r_all) >= min_equiv_diam_m
        and int(in_ctr_all.sum()) >= 8
        and ctr_low_ratio >= 0.80
        and top_center_ratio_all <= 0.10
        and top_outer_ratio_all >= 0.70
        and ring_sectors_all >= 1
    )

    is_hollow = (
        (
            equiv_diam_m >= min_equiv_diam_m
            and center_void_ratio >= min_center_void_ratio
            and ring_sectors >= min_ring_sectors
        )
        or is_deep_hollow_oblique
        or is_partial_arc_deep_cavity
    )
    return {
        "is_hollow_rim": bool(is_hollow),
        "equiv_diam_m": round(equiv_diam_m, 4),
        "center_void_ratio": round(center_void_ratio, 4),
        "ring_sector_coverage": int(ring_sectors),
        "center_low_cavity_ratio": round(ctr_low_ratio, 4),
        "deep_hollow_oblique": bool(is_deep_hollow_oblique),
        "partial_arc_deep_cavity": bool(is_partial_arc_deep_cavity),
    }


def estimate_obb_xy_spans_m(
    scene: LocalPointCloudScene,
    u_axis: np.ndarray,
    v_axis: np.ndarray,
) -> tuple[float, float]:
    """对顶面投影点云拟合抗边缘毛刺 2D 最小外接矩形 (OBB)，返回 (major_span_m, minor_span_m)。"""
    pts = scene.object_points_base
    uv = np.column_stack((pts @ u_axis, pts @ v_axis)).astype(np.float64)
    if len(uv) < 5:
        return scene.object_xy_span_m
    c_med = np.median(uv, axis=0)
    rad = np.linalg.norm(uv - c_med, axis=1)
    uv_core = uv[rad <= float(np.percentile(rad, 97))] if len(uv) >= 30 else uv
    if len(uv_core) < 5:
        uv_core = uv
    _, _, angle_deg = cv2.minAreaRect(uv_core.astype(np.float32))
    ang = math.radians(float(angle_deg))
    ca, sa = math.cos(ang), math.sin(ang)
    rot = np.array([[ca, sa], [-sa, ca]], dtype=np.float64)
    uv_rot = (uv - c_med) @ rot.T
    span0 = float(np.percentile(uv_rot[:, 0], 98) - np.percentile(uv_rot[:, 0], 2))
    span1 = float(np.percentile(uv_rot[:, 1], 98) - np.percentile(uv_rot[:, 1], 2))
    return max(span0, span1), min(span0, span1)


def _build_tcp_frame(center: np.ndarray, approach_z: np.ndarray, closing_y: np.ndarray) -> np.ndarray:
    """由中心点、接近轴(+Z)与闭合轴(+Y)构造正交 4x4 TCP 矩阵。"""
    z = np.asarray(approach_z, dtype=np.float64)
    z /= np.linalg.norm(z)
    y = np.asarray(closing_y, dtype=np.float64)
    y = y - float(np.dot(y, z)) * z
    yn = float(np.linalg.norm(y))
    if yn < 1e-8:
        raise ValueError("approach 与 closing 轴共线")
    y /= yn
    x = np.cross(y, z)
    x /= np.linalg.norm(x)
    t = np.eye(4, dtype=np.float64)
    t[:3, 0] = x
    t[:3, 1] = y
    t[:3, 2] = z
    t[:3, 3] = center
    return t


def _check_finger_clearance_in_cloud(
    pts_base: np.ndarray,
    tcp: np.ndarray,
    approach_opening_m: float,
    *,
    finger_thickness_m: float = 0.014,
    finger_width_x_m: float = 0.024,
    finger_depth_z_m: float = 0.042,
    palm_clearance_z_m: float = 0.065,
) -> tuple[bool, int]:
    """在局部 TCP 坐标系中检查两根夹爪指尖实体与手掌区域是否与物体点云穿模。"""
    rel = (pts_base - tcp[:3, 3]) @ tcp[:3, :3]  # 转换到 TCP 坐标系 (+X, +Y闭合, +Z接近)
    half_open = 0.5 * approach_opening_m
    half_x = 0.5 * finger_width_x_m

    # 左右两指实体占用盒：Y ∈ [half_open, half_open + finger_thickness] 与对称负侧
    # Z ∈ [-finger_depth_z_m, +0.008]（TCP 原点位于指尖远端，负 Z 朝向腕部/手掌）
    in_z = (rel[:, 2] >= -finger_depth_z_m) & (rel[:, 2] <= 0.008)
    in_x = np.abs(rel[:, 0]) <= half_x
    hit_pos_finger = in_z & in_x & (rel[:, 1] >= half_open) & (rel[:, 1] <= half_open + finger_thickness_m)
    hit_neg_finger = in_z & in_x & (rel[:, 1] <= -half_open) & (rel[:, 1] >= -(half_open + finger_thickness_m))

    # 手掌底座撞击检查（Z ∈ [-palm_clearance_z_m, -finger_depth_z_m] 且跨越整个指距）
    hit_palm = (
        (rel[:, 2] >= -palm_clearance_z_m)
        & (rel[:, 2] < -finger_depth_z_m)
        & (np.abs(rel[:, 0]) <= half_x + 0.008)
        & (np.abs(rel[:, 1]) <= half_open + finger_thickness_m)
    )
    collisions = int((hit_pos_finger | hit_neg_finger | hit_palm).sum())

    # 同时验证两指之间确实夹住了足够密度的物体表面点
    between = (
        (rel[:, 2] >= -0.028)
        & (rel[:, 2] <= 0.015)
        & (np.abs(rel[:, 0]) <= half_x + 0.006)
        & (np.abs(rel[:, 1]) < half_open - 0.002)
    )
    return (collisions <= 2 and int(between.sum()) >= 8), collisions


class AntipodalPointCloudGraspGenerator(BaseGrasp6DoFGenerator):
    """通用单帧点云 6-DoF 抓取位姿生成器（纯几何+物理力闭合，不硬编码物体类别）。"""

    def __init__(
        self,
        *,
        max_gripper_opening_m: float = 0.092,
        min_grasp_width_m: float = 0.004,
        max_solid_width_m: float = 0.078,
        opening_margin_m: float = 0.024,
        pregrasp_above_top_m: float = 0.112,
        lift_distance_m: float = 0.100,
        max_tilt_deg: float = 22.0,
        vertical_to_base: bool = False,
        top_k: int = 24,
    ) -> None:
        self.max_gripper_opening_m = float(max_gripper_opening_m)
        self.min_grasp_width_m = float(min_grasp_width_m)
        self.max_solid_width_m = float(max_solid_width_m)
        self.opening_margin_m = float(opening_margin_m)
        self.pregrasp_above_top_m = float(pregrasp_above_top_m)
        self.lift_distance_m = float(lift_distance_m)
        self.max_tilt_deg = float(max_tilt_deg)
        self.vertical_to_base = bool(vertical_to_base)
        self.top_k = int(top_k)

    def _plane_basis(self, plane_n: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        ref = np.array([1.0, 0.0, 0.0], dtype=np.float64)
        if abs(float(np.dot(ref, plane_n))) > 0.9:
            ref = np.array([0.0, 1.0, 0.0], dtype=np.float64)
        u = ref - float(np.dot(ref, plane_n)) * plane_n
        u /= np.linalg.norm(u)
        v = np.cross(plane_n, u)
        v /= np.linalg.norm(v)
        return u, v

    def _make_candidate(
        self,
        *,
        center: np.ndarray,
        approach_z: np.ndarray,
        closing_y: np.ndarray,
        plane_n: np.ndarray,
        pregrasp_back_m: float,
        width_m: float,
        approach_opening_m: float,
        close_target_m: float,
        score: float,
        p1: np.ndarray,
        p2: np.ndarray,
        grasp_mode: str,
        diagnostics: dict | None = None,
    ) -> GraspCandidate6DoF:
        tcp = _build_tcp_frame(center, approach_z, closing_y)
        pregrasp = tcp.copy()
        pregrasp[:3, 3] = center - float(pregrasp_back_m) * tcp[:3, 2]
        lift = tcp.copy()
        lift[:3, 3] = center + self.lift_distance_m * plane_n
        tilt_cos = float(np.clip(np.dot(tcp[:3, 2], -plane_n), -1.0, 1.0))
        tilt_deg = math.degrees(math.acos(tilt_cos))
        return GraspCandidate6DoF(
            tcp_pose=tcp,
            pregrasp_pose=pregrasp,
            lift_pose=lift,
            width_m=float(width_m),
            approach_opening_m=float(approach_opening_m),
            close_target_m=float(close_target_m),
            score=float(score),
            contact_p1_base=p1.copy(),
            contact_p2_base=p2.copy(),
            grasp_mode=grasp_mode,
            approach_tilt_deg=float(tilt_deg),
            backend="pointcloud_antipodal_6dof",
            diagnostics=dict(diagnostics or {}),
        )

    def _sample_solid_antipodal(
        self,
        scene: LocalPointCloudScene,
        u_axis: np.ndarray,
        v_axis: np.ndarray,
    ) -> list[GraspCandidate6DoF]:
        """策略 1：适用于任意可横跨夹持的实心/条状/异形物体（方块、西葫芦、瓶、盒等）。"""
        pts = scene.object_points_base
        nrm = scene.object_normals_base
        pn = scene.support_plane_normal
        pd = scene.support_plane_offset
        heights = pts @ pn + pd
        h_top = scene.object_height_m
        # 充分下插至物体中下部稳抓区（58% 高度，如 50mm 方块下插 29mm、离地仍有 ~21mm 余量），并保底离地 >= 8mm
        insertion = float(np.clip(0.58 * h_top, 0.016, 0.030))
        grasp_h = max(0.008, h_top - insertion)
        actual_insertion = max(0.008, h_top - grasp_h)
        pregrasp_back_m = actual_insertion + self.pregrasp_above_top_m

        # 仅当物体的短轴跨度有可能被夹爪张口包容时执行横跨力闭合
        if scene.object_xy_span_m[1] > self.max_solid_width_m + 0.025:
            return []

        # 使用上半部点云质心作稳定锚点
        upper_mask = heights >= max(0.006, 0.45 * h_top)
        upper_pts = pts[upper_mask] if int(upper_mask.sum()) >= 20 else pts
        anchor_xy = upper_pts.mean(axis=0)
        anchor_h = float(anchor_xy @ pn + pd)
        center_base = anchor_xy + (grasp_h - anchor_h) * pn

        # 顺应机械臂朝向的自然外倾方向（从基座指向目标的水平径向）
        radial = center_base - float(np.dot(center_base, pn)) * pn
        rad_norm = float(np.linalg.norm(radial))
        radial_unit = (radial / rad_norm) if rad_norm > 1e-5 else u_axis

        tilt_specs = [0.0] if self.vertical_to_base else ([0.0, 10.0, 18.0] if self.max_tilt_deg >= 18.0 else [0.0, self.max_tilt_deg])
        base_down = np.array([0.0, 0.0, -1.0], dtype=np.float64)
        candidates: list[GraspCandidate6DoF] = []

        # 水平方向扫描 0..170°（每 10°）
        for deg in range(0, 180, 10):
            ang = math.radians(deg)
            y_horiz = math.cos(ang) * u_axis + math.sin(ang) * v_axis
            x_horiz = np.cross(y_horiz, -pn)
            x_horiz /= np.linalg.norm(x_horiz)

            rel = pts - center_base
            x_proj = rel @ x_horiz
            y_proj = rel @ y_horiz
            z_proj = heights - grasp_h

            # 在中心切片走廊内求真实对跖端点：Z 上限必须覆盖整个物体顶面（actual_insertion + 15mm），
            # 防止高物体 (>=48mm) 俯视只有顶面点云时被硬编码 28mm 截断导致只剩边缘噪点
            corridor = (
                (np.abs(x_proj) <= 0.018)
                & (z_proj >= -0.014)
                & (z_proj <= actual_insertion + 0.015)
            )
            if int(corridor.sum()) < 10:
                continue
            y_slice = y_proj[corridor]
            y_lo = float(np.percentile(y_slice, 3))
            y_hi = float(np.percentile(y_slice, 97))
            width = y_hi - y_lo
            min_valid_width = max(self.min_grasp_width_m, 0.65 * float(scene.object_xy_span_m[1]))
            if not (min_valid_width <= width <= self.max_solid_width_m):
                continue

            # 自动将中心对齐至该切片两接触点精确中点（并限制偏离顶面质心 <= 18mm 防边缘噪点拖偏）
            y_mid = float(np.clip(0.5 * (y_lo + y_hi), -0.018, 0.018))
            c_refined = center_base + y_mid * y_horiz
            p1 = center_base + y_lo * y_horiz
            p2 = center_base + y_hi * y_horiz

            # 侧壁对跖法向一致性打分（检查两侧边缘点法向是否指向外侧 ±y_horiz）
            left_band = corridor & (y_proj <= y_lo + 0.008)
            right_band = corridor & (y_proj >= y_hi - 0.008)
            if int(left_band.sum()) >= 2 and int(right_band.sum()) >= 2:
                n_left = nrm[left_band].mean(axis=0)
                n_right = nrm[right_band].mean(axis=0)
                align_l = max(0.0, float(np.dot(n_left, -y_horiz)))
                align_r = max(0.0, float(np.dot(n_right, y_horiz)))
                antipodal_score = 0.5 * (align_l + align_r)
            else:
                antipodal_score = 0.45

            # 窄边优先奖赏（对细长物体如西葫芦自动锁定短轴垂直夹持，对方块均匀稳定）
            width_compactness = 1.0 - (width / self.max_gripper_opening_m)
            # 居中稳定性：点云分布尽量对称于抓取中心
            sym_err = abs(float(np.median(y_slice)) - y_mid) / max(width, 0.01)
            sym_score = max(0.0, 1.0 - 2.0 * sym_err)
            # 切片覆盖密度
            coverage_score = min(1.0, int(corridor.sum()) / 60.0)

            # 实心物体下插前保持满张开 (92mm)，最大化两侧包络容差，到位后再闭爪（不再提前收窄碰歪物体）
            opening = self.max_gripper_opening_m
            close_target = max(0.0, width - 0.024)

            for tilt_deg in tilt_specs:
                tilt_rad = math.radians(tilt_deg)
                if self.vertical_to_base:
                    # 严格对齐基座竖直向下 (flange_tilt=0° <= 5°)，100% 激活原厂近场深度标定域并消除斜视杆臂偏差
                    approach = base_down.copy()
                else:
                    approach = -math.cos(tilt_rad) * pn + math.sin(tilt_rad) * radial_unit
                    approach /= np.linalg.norm(approach)
                # 评估双向闭合 (+Y / -Y)，保留与腕部更顺手的一侧（由后续 IK 自动择优）
                for sign in (1.0, -1.0):
                    y_vec = sign * y_horiz
                    tcp = _build_tcp_frame(c_refined, approach, y_vec)
                    clear_ok, col_cnt = _check_finger_clearance_in_cloud(pts, tcp, opening)
                    if not clear_ok:
                        continue
                    tilt_penalty = 0.06 * (tilt_deg / 20.0)
                    score = (
                        0.38 * width_compactness
                        + 0.27 * sym_score
                        + 0.20 * antipodal_score
                        + 0.15 * coverage_score
                        - tilt_penalty
                        - 0.05 * col_cnt
                    )
                    candidates.append(
                        self._make_candidate(
                            center=c_refined,
                            approach_z=approach,
                            closing_y=y_vec,
                            plane_n=pn,
                            pregrasp_back_m=pregrasp_back_m,
                            width_m=width,
                            approach_opening_m=opening,
                            close_target_m=close_target,
                            score=score,
                            p1=p1 if sign > 0 else p2,
                            p2=p2 if sign > 0 else p1,
                            grasp_mode="solid_antipodal",
                            diagnostics=dict(
                                deg=deg,
                                antipodal_score=round(antipodal_score, 3),
                                sym_score=round(sym_score, 3),
                                corridor_pts=int(corridor.sum()),
                                cloud_collisions=col_cnt,
                            ),
                        )
                    )
        return candidates

    def _sample_rim_wall(
        self,
        scene: LocalPointCloudScene,
        u_axis: np.ndarray,
        v_axis: np.ndarray,
        *,
        ref_xy_base: tuple[float, float] | None = None,
        allow_small_cup: bool = False,
    ) -> list[GraspCandidate6DoF]:
        """策略 2：适用于空心容器/薄壁边缘（如碗、纸杯、托盘沿），无需硬编码类别。"""
        pts = scene.object_points_base
        pn = scene.support_plane_normal
        pd = scene.support_plane_offset
        heights = pts @ pn + pd
        h_top = scene.object_height_m
        major_span, minor_span = scene.object_xy_span_m

        min_span = 0.048 if allow_small_cup else 0.072
        min_outer_r = 0.024 if allow_small_cup else 0.036
        if major_span < min_span or h_top < 0.020:
            return []

        # 提取上沿高点环带（高度位于 top 70%..100%）
        rim_mask = heights >= (h_top - max(0.015, 0.28 * h_top))
        rim_pts = pts[rim_mask]
        if len(rim_pts) < 25:
            return []

        # 估计边缘环中心（在支撑平面投影的包围盒中心）
        rim_u = rim_pts @ u_axis
        rim_v = rim_pts @ v_axis
        cu = 0.5 * (float(np.percentile(rim_u, 2)) + float(np.percentile(rim_u, 98)))
        cv = 0.5 * (float(np.percentile(rim_v, 2)) + float(np.percentile(rim_v, 98)))
        center_h = float(np.median(rim_pts @ pn + pd))
        ring_center = cu * u_axis + cv * v_axis + (center_h - pd) * pn

        rel_rim = rim_pts - ring_center
        ru = rel_rim @ u_axis
        rv = rel_rim @ v_axis
        radii = np.hypot(ru, rv)
        # 检查是否确实存在中空环带特征（中心 35% 半径内几乎没有与上沿等高的点）
        outer_r = float(np.percentile(radii, 92))
        inner_high_ratio = float((radii < 0.38 * outer_r).mean())
        if outer_r < min_outer_r or inner_high_ratio > 0.25:
            # 通用单弧薄壁容器回退：仅一侧口沿有深度时，改用全物体水平轮廓中心作为真实环心，
            # 避免把局部弧段自身误判为实心点或算歪闭合径向
            uv_all = np.column_stack((pts @ u_axis, pts @ v_axis))
            cu_all = 0.5 * (float(np.percentile(uv_all[:, 0], 2)) + float(np.percentile(uv_all[:, 0], 98)))
            cv_all = 0.5 * (float(np.percentile(uv_all[:, 1], 2)) + float(np.percentile(uv_all[:, 1], 98)))
            r_all = 0.5 * min(
                float(np.percentile(uv_all[:, 0], 98) - np.percentile(uv_all[:, 0], 2)),
                float(np.percentile(uv_all[:, 1], 98) - np.percentile(uv_all[:, 1], 2)),
            )
            rel_all = uv_all - np.array([cu_all, cv_all])
            in_ctr_all = np.hypot(rel_all[:, 0], rel_all[:, 1]) <= (0.45 * max(r_all, 1e-4))
            ctr_low_ratio = (
                float((heights[in_ctr_all] < 0.50 * h_top).mean())
                if int(in_ctr_all.sum()) >= 8
                else 0.0
            )
            if r_all < min_outer_r or ctr_low_ratio < 0.75:
                return []
            ring_center = cu_all * u_axis + cv_all * v_axis + (center_h - pd) * pn
            rel_rim = rim_pts - ring_center
            ru = rel_rim @ u_axis
            rv = rel_rim @ v_axis
            radii = np.hypot(ru, rv)
            outer_r = float(np.percentile(radii, 92))
            inner_high_ratio = float((radii < 0.38 * outer_r).mean())
            if outer_r < min_outer_r or inner_high_ratio > 0.25:
                return []

        # 对齐原厂碗沿抓取深度 (24mm)，并保证预抓取位稳居碗沿上方 +11.2cm 近场标定区
        rim_insertion = float(np.clip(0.45 * h_top, 0.018, 0.024))
        grasp_h = max(0.010, h_top - rim_insertion)
        rim_pregrasp_back_m = max(0.014, h_top - grasp_h) + self.pregrasp_above_top_m
        base_down = np.array([0.0, 0.0, -1.0], dtype=np.float64)
        candidates: list[GraspCandidate6DoF] = []
        angles = np.arctan2(rv, ru)

        # 沿边缘 360° 采样 16 个方位角
        for k_idx in range(16):
            theta = -math.pi + 2.0 * math.pi * k_idx / 16.0
            d_ang = np.abs(np.arctan2(np.sin(angles - theta), np.cos(angles - theta)))
            sector = d_ang <= math.radians(15.0)
            if int(sector.sum()) < 4:
                continue
            sec_r = radii[sector]
            r_in = float(np.percentile(sec_r, 12))
            r_out = float(np.percentile(sec_r, 92))
            wall_thick = max(0.004, r_out - r_in)
            if wall_thick > 0.032:
                continue
            r_mid = 0.5 * (r_in + r_out)
            rad_dir = math.cos(theta) * u_axis + math.sin(theta) * v_axis
            c_rim = ring_center + r_mid * rad_dir
            c_rim = c_rim + (grasp_h - float(c_rim @ pn + pd)) * pn
            p_in = ring_center + r_in * rad_dir + (grasp_h - float(ring_center @ pn + pd)) * pn
            p_out = ring_center + r_out * rad_dir + (grasp_h - float(ring_center @ pn + pd)) * pn

            opening = min(0.056, max(wall_thick + 0.026, 0.036))
            close_target = 0.0

            for tilt_deg in ([0.0] if self.vertical_to_base else (0.0, 10.0)):
                tilt_rad = math.radians(tilt_deg)
                if self.vertical_to_base:
                    approach = base_down.copy()
                else:
                    # 微倾时腕部略微偏向碗外，避免手指内侧刮碰另一侧碗壁
                    approach = -math.cos(tilt_rad) * pn - math.sin(tilt_rad) * rad_dir
                    approach /= np.linalg.norm(approach)
                tcp = _build_tcp_frame(c_rim, approach, rad_dir)
                clear_ok, col_cnt = _check_finger_clearance_in_cloud(
                    pts, tcp, opening, finger_thickness_m=0.012, finger_depth_z_m=0.036
                )
                if not clear_ok:
                    continue
                # 优先选择靠近机械臂基座侧的碗沿（伸展更短、力矩更小、更不易碰狗头）
                dist_to_base = float(np.linalg.norm(c_rim[:2]))
                prox_score = max(0.0, 1.0 - max(0.0, dist_to_base - 0.25) / 0.40)
                density_score = min(1.0, int(sector.sum()) / 15.0)
                thin_score = max(0.0, 1.0 - wall_thick / 0.035)
                if ref_xy_base is not None:
                    # 近距细校验阶段强锁定上一轮参考碗沿，避免 16 个方位角独立重选引起跨弧换边漂移
                    d_ref = float(math.hypot(float(c_rim[0]) - float(ref_xy_base[0]), float(c_rim[1]) - float(ref_xy_base[1])))
                    lock_score = math.exp(-((d_ref / 0.030) ** 2))
                    far_pen = 0.35 if d_ref > 0.065 else 0.0
                    score = (
                        0.58 * lock_score
                        + 0.16 * prox_score
                        + 0.14 * thin_score
                        + 0.12 * density_score
                        - far_pen
                        - 0.05 * (tilt_deg / 10.0)
                        - 0.05 * col_cnt
                    )
                else:
                    score = 0.42 * prox_score + 0.30 * thin_score + 0.28 * density_score - 0.05 * (tilt_deg / 10.0) - 0.05 * col_cnt
                candidates.append(
                    self._make_candidate(
                        center=c_rim,
                        approach_z=approach,
                        closing_y=rad_dir,
                        plane_n=pn,
                        pregrasp_back_m=rim_pregrasp_back_m,
                        width_m=wall_thick,
                        approach_opening_m=opening,
                        close_target_m=close_target,
                        score=score,
                        p1=p_in,
                        p2=p_out,
                        grasp_mode="rim_wall",
                        diagnostics=dict(
                            theta_deg=round(math.degrees(theta), 1),
                            outer_r_m=round(outer_r, 4),
                            wall_thick_m=round(wall_thick, 4),
                            sector_pts=int(sector.sum()),
                            cloud_collisions=col_cnt,
                        ),
                    )
                )
        return candidates

    def generate(
        self,
        scene: LocalPointCloudScene,
        *,
        ref_xy_base: tuple[float, float] | None = None,
        force_mode: str | None = None,
        grasp_mode: str = "legacy_class",
    ) -> list[GraspCandidate6DoF]:
        u_axis, v_axis = self._plane_basis(scene.support_plane_normal)
        raw: list[GraspCandidate6DoF] = []
        mode = str(force_mode).strip() if force_mode else None
        routing = str(grasp_mode or "legacy_class").strip()

        if routing == "auto_geometry" and mode is None:
            # 严格按“第一步先判中空环、第二步再判实心短边宽度”路由
            topo = detect_hollow_rim_topology(scene, u_axis, v_axis)
            if topo.get("is_hollow_rim"):
                raw.extend(
                    self._sample_rim_wall(
                        scene,
                        u_axis,
                        v_axis,
                        ref_xy_base=ref_xy_base,
                        allow_small_cup=True,
                    )
                )
            else:
                _, obb_minor_m = estimate_obb_xy_spans_m(scene, u_axis, v_axis)
                if obb_minor_m > self.max_solid_width_m:
                    raise ObjectTooWideError(
                        f"OBJECT_TOO_WIDE: 实心物体 OBB 短边宽度 {obb_minor_m*1000:.1f}mm > "
                        f"{self.max_solid_width_m*1000:.1f}mm，Fail-Closed 拒抓"
                    )
                raw.extend(self._sample_solid_antipodal(scene, u_axis, v_axis))
        elif mode == "rim_wall":
            raw.extend(
                self._sample_rim_wall(
                    scene,
                    u_axis,
                    v_axis,
                    ref_xy_base=ref_xy_base,
                    allow_small_cup=(routing == "auto_geometry"),
                )
            )
            if not raw:
                # 极近距若仅见局部窄弧导致环检为空，降级到局部薄壁采样并受 ref_xy_base 严格锁边
                raw.extend(self._sample_solid_antipodal(scene, u_axis, v_axis))
        elif mode == "solid_antipodal":
            raw.extend(self._sample_solid_antipodal(scene, u_axis, v_axis))
        else:
            raw.extend(self._sample_solid_antipodal(scene, u_axis, v_axis))
            raw.extend(self._sample_rim_wall(scene, u_axis, v_axis, ref_xy_base=ref_xy_base))

        # 近距细校验传入 ref_xy_base 时，若存在距参考点 <= 75mm 的候选，直接剔除跨物体/跨碗对侧跳边候选
        if ref_xy_base is not None and raw:
            rx, ry = float(ref_xy_base[0]), float(ref_xy_base[1])
            near_ref = [
                c for c in raw
                if math.hypot(float(c.tcp_pose[0, 3]) - rx, float(c.tcp_pose[1, 3]) - ry) <= 0.075
            ]
            if near_ref:
                raw = near_ref
        raw.sort(key=lambda c: c.score, reverse=True)

        # 位姿多样性 NMS：避免 Top-K 挤在几乎完全相同的抓点与角度上
        selected: list[GraspCandidate6DoF] = []
        for cand in raw:
            too_close = False
            for prev in selected:
                pos_d = float(np.linalg.norm(cand.tcp_pose[:3, 3] - prev.tcp_pose[:3, 3]))
                y_cos = abs(float(np.dot(cand.tcp_pose[:3, 1], prev.tcp_pose[:3, 1])))
                z_cos = float(np.dot(cand.tcp_pose[:3, 2], prev.tcp_pose[:3, 2]))
                if pos_d < 0.012 and y_cos > math.cos(math.radians(15.0)) and z_cos > math.cos(math.radians(8.0)):
                    too_close = True
                    break
            if not too_close:
                selected.append(cand)
            if len(selected) >= self.top_k:
                break
        return selected

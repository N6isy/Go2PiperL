"""6-DoF 点云抓取统一数据结构（严格对齐 PiPER-L TCP 约定：+Y 闭合，+Z 接近）。"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any
import numpy as np


@dataclass(frozen=True)
class LocalPointCloudScene:
    """在 piper_l_base 坐标系下提取的局部目标点云与支撑地面信息。"""
    object_points_base: np.ndarray          # (N, 3) 净化后的目标 3D 点云
    object_normals_base: np.ndarray         # (N, 3) 朝向相机的单位表面法向
    support_plane_normal: np.ndarray        # (3,) 朝上的支撑平面单位法向
    support_plane_offset: float             # 平面方程 n·p + d = 0 中的 d
    base_from_camera: np.ndarray            # (4, 4) 相机光心到 piper_l_base 变换
    camera_origin_base: np.ndarray          # (3,) 相机光心在 piper_l_base 中的坐标
    object_centroid_base: np.ndarray        # (3,) 目标点云质心
    object_height_m: float                  # 目标点云相对支撑面的最大有效高度 (95 分位)
    object_xy_span_m: tuple[float, float]   # 沿主轴/次轴的水平跨度 (major_m, minor_m)
    class_hint: str = "unknown"             # 仅作日志记录，不参与硬编码抓取策略分支


@dataclass(frozen=True)
class GraspCandidate6DoF:
    """单个 6-DoF 平行夹爪抓取候选（位于 piper_l_base 坐标系）。"""
    tcp_pose: np.ndarray                    # (4, 4) 抓取位姿 (+Y 闭合，+Z 接近)
    pregrasp_pose: np.ndarray               # (4, 4) 沿 -Z 后退的预抓取位姿
    lift_pose: np.ndarray                   # (4, 4) 沿支撑面法向抬升后的位姿
    width_m: float                          # 点云测得的实际夹持净宽
    approach_opening_m: float               # 接近时夹爪张开宽度 (<= 0.092m)
    close_target_m: float                   # 闭合目标宽度
    score: float                            # 综合几何力闭合质量分 [0, 1+]
    contact_p1_base: np.ndarray             # (3,) 左侧接触点
    contact_p2_base: np.ndarray             # (3,) 右侧接触点
    grasp_mode: str                         # "solid_antipodal" 或 "rim_wall"
    approach_tilt_deg: float                # 接近轴相对竖直向下的倾角 (度)
    backend: str = "pointcloud_antipodal_6dof"
    diagnostics: dict[str, Any] = field(default_factory=dict)


@dataclass(frozen=True)
class FilteredGraspSolution:
    """通过真实 STL 防戳地 + PiPER-L URDF 三段式 IK + Go2 28 部件碰撞筛选的可行解。"""
    candidate: GraspCandidate6DoF
    q_start_rad: tuple[float, ...]
    q_pregrasp_rad: tuple[float, ...]
    q_grasp_rad: tuple[float, ...]
    q_lift_rad: tuple[float, ...]
    finger_ground_clearance_m: float        # grasp 位姿下真实 STL 指尖离支撑面最小净空
    go2_min_clearance_m: float              # 整段轨迹离 Go2 28 部件包络的最小估计净空
    joint_travel_rad: float                 # q_start -> q_pregrasp -> q_grasp 总 L2 关节行程
    total_score: float                      # 融合几何质量与运动学平滑度的最终排序分
    lifted_for_floor_m: float = 0.0         # 为满足 4mm 离地硬红线所做的安全微抬量

"""篮子周边面向可达区（Basket Approach Zone）动态选点与范围判定（纯数学，无 ROS 运动调用）。"""

from __future__ import annotations

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class BasketZoneConfig:
    center_x_m: float
    center_y_m: float
    approach_standoff_m: float = 1.28
    zone_handoff_radius_m: float = 1.42
    target_handoff_radius_m: float = 0.32
    visual_zone_radius_m: float = 1.85
    max_cell_cost: int = 50


def project_basket_center_from_rgbd(
    robot_map_pose: tuple[float, float, float],
    near_depth_m: float,
    bearing_deg: float,
    *,
    camera_offset_x_m: float = 0.28,
    basket_half_depth_m: float = 0.20,
) -> tuple[float, float]:
    """根据机器狗地图位姿 (x, y, yaw_rad) 与前视 D435i 黄篮观测，投影篮子中心在 map 中的坐标。

    注：``bearing_deg`` 与 ``YellowBasketDetector`` 保持一致：像素在画面右侧（车体右侧）为正，
    因此在 ROS 右手系（+Z 向上，向左为正角）中射线偏角为 ``-radians(bearing_deg)``。
    """
    rx, ry, yaw_rad = float(robot_map_pose[0]), float(robot_map_pose[1]), float(robot_map_pose[2])
    depth = float(near_depth_m)
    bearing_rad = math.radians(float(bearing_deg))
    if not all(math.isfinite(v) for v in (rx, ry, yaw_rad, depth, bearing_rad)) or depth <= 0.0:
        raise ValueError("invalid pose or RGB-D observation for basket projection")
    # 前视相机光心在 map 坐标系中的位置
    cam_x = rx + camera_offset_x_m * math.cos(yaw_rad)
    cam_y = ry + camera_offset_x_m * math.sin(yaw_rad)
    # 沿相机射线延伸到篮子前壁 + 半个篮子深度
    ray_yaw = yaw_rad - bearing_rad
    center_dist = depth + basket_half_depth_m
    return (
        cam_x + center_dist * math.cos(ray_yaw),
        cam_y + center_dist * math.sin(ray_yaw),
    )


def infer_basket_center(
    staging_pose: tuple[float, float, float],
    nominal_standoff_m: float = 0.85,
) -> tuple[float, float]:
    """根据传统前向预停靠位姿 (x, y, yaw_deg) 推算黄色篮子中心坐标。"""
    sx, sy, syaw_deg = staging_pose
    yaw = math.radians(syaw_deg)
    return (
        sx + nominal_standoff_m * math.cos(yaw),
        sy + nominal_standoff_m * math.sin(yaw),
    )


def load_basket_zone_config(document: dict, staging_pose: tuple[float, float, float]) -> BasketZoneConfig:
    """从 real_mission.local.yaml 读取篮子中心与周边可达区参数（缺失时按 staging_pose 安全推算）。"""
    drop_zone = document.get("drop_zone") or {}
    center_doc = drop_zone.get("basket_center") or {}
    if "x_m" in center_doc and "y_m" in center_doc:
        cx, cy = float(center_doc["x_m"]), float(center_doc["y_m"])
    else:
        cx, cy = infer_basket_center(staging_pose)
    standoff = float(center_doc.get("approach_standoff_m", 1.28))
    zone_radius = float(center_doc.get("zone_handoff_radius_m", 1.42))
    target_radius = float(center_doc.get("target_handoff_radius_m", 0.32))
    visual_radius = float(center_doc.get("visual_zone_radius_m", 1.85))
    if not all(math.isfinite(v) for v in (cx, cy, standoff, zone_radius, target_radius, visual_radius)):
        raise ValueError("basket approach zone contains non-finite parameters")
    if standoff <= 0.35 or zone_radius < standoff:
        raise ValueError("invalid basket approach zone radii")
    return BasketZoneConfig(
        center_x_m=cx,
        center_y_m=cy,
        approach_standoff_m=standoff,
        zone_handoff_radius_m=zone_radius,
        target_handoff_radius_m=target_radius,
        visual_zone_radius_m=visual_radius,
    )


def grid_cell_cost(grid, x_m: float, y_m: float) -> int | None:
    """查询 OccupancyGrid 在地图坐标 (x_m, y_m) 的代价值（-1 表示未知，0..100 表示占用代价）。"""
    if grid is None:
        return None
    info = grid.info
    if (
        info.resolution <= 0.0
        or info.width <= 0
        or info.height <= 0
        or not math.isfinite(info.resolution)
        or not math.isfinite(info.origin.position.x)
        or not math.isfinite(info.origin.position.y)
    ):
        return None
    ix = math.floor((x_m - info.origin.position.x) / info.resolution)
    iy = math.floor((y_m - info.origin.position.y) / info.resolution)
    if not (0 <= ix < info.width and 0 <= iy < info.height):
        return None
    idx = iy * info.width + ix
    if idx >= len(grid.data):
        return None
    return int(grid.data[idx])


def select_approach_pose(
    robot_xy: tuple[float, float],
    zone: BasketZoneConfig,
    fallback_staging: tuple[float, float, float],
    *,
    costmap=None,
    point_allowed=None,
) -> tuple[tuple[float, float, float], str]:
    """在篮子周边可达环带上选择离机器狗最顺路且无障碍的面向篮子目标位姿 (x, y, yaw_deg)。"""
    rx, ry = float(robot_xy[0]), float(robot_xy[1])
    cx, cy = zone.center_x_m, zone.center_y_m
    dx, dy = rx - cx, ry - cy
    if math.hypot(dx, dy) < 0.05:
        base_angle = math.radians(fallback_staging[2]) + math.pi
    else:
        base_angle = math.atan2(dy, dx)

    # 先尝试正对机器人方向的环带点，再对称向两侧每 15° 搜索最顺路的无障碍点
    offsets_deg = [0]
    for step in range(15, 181, 15):
        offsets_deg.append(step)
        if step < 180:
            offsets_deg.append(-step)

    for offset in offsets_deg:
        theta = base_angle + math.radians(offset)
        gx = cx + zone.approach_standoff_m * math.cos(theta)
        gy = cy + zone.approach_standoff_m * math.sin(theta)
        if point_allowed is not None and not point_allowed(gx, gy):
            continue
        if costmap is not None:
            cost = grid_cell_cost(costmap, gx, gy)
            if cost is None or cost < 0 or cost > zone.max_cell_cost:
                continue
        face_yaw_deg = math.degrees(math.atan2(cy - gy, cx - gx))
        return (gx, gy, face_yaw_deg), f"basket_zone_ring(offset={offset:+d}deg,r={zone.approach_standoff_m:.2f}m)"

    return fallback_staging, "fallback_recorded_staging_pose"


def within_basket_approach_zone(
    robot_xy: tuple[float, float],
    selected_target_xy: tuple[float, float],
    zone: BasketZoneConfig,
) -> tuple[bool, float, float]:
    """判定机器狗是否已进入篮子周边接管范围（满足任一半径即可退出 Nav2 交由闭环面篮与视觉停靠）。"""
    rx, ry = float(robot_xy[0]), float(robot_xy[1])
    dist_center = math.hypot(rx - zone.center_x_m, ry - zone.center_y_m)
    dist_target = math.hypot(rx - selected_target_xy[0], ry - selected_target_xy[1])
    in_zone = (
        math.isfinite(dist_center)
        and math.isfinite(dist_target)
        and (
            dist_center <= zone.zone_handoff_radius_m
            or dist_target <= zone.target_handoff_radius_m
        )
    )
    return in_zone, dist_center, dist_target

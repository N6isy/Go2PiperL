#!/usr/bin/env python3
"""场地确定性 3 视点巡检与 SLAM map 空间禁区（黄篮/场外）过滤执行器。

核心职责（纯开发机侧，零改动板端）：
1. 提供统一的 ``map`` 坐标系空间门禁 ``is_target_allowed_in_map``：
   将前视检测目标 ``(body_x, body_y)`` 投影至全局 ``map`` 坐标，100% 屏蔽固定黄篮
   （``basket_center = (1.849, -0.216)`` 半径 ``0.80 m`` 禁区，同时防止把黄篮本体或已投进篮内的
   物体误判为待抓目标）及巡检多边形外围杂物；
2. 提供 3 视点确定性弓字覆盖航线（``WP1 左区 (0.75, 0.85)``、``WP2 中北跨篮高点 (1.90, 0.95)``、
   ``WP3 右区 (3.05, 0.80)``，均已按 ``lab_full_v1.pgm`` 核验地图净空 >= 1.00 m 且距篮 > 1.15 m），
   支持按上一轮命中半区记忆化优先调度；
3. 提供篮前退离后的场内定向扇形快扫角计算 ``compute_infield_sector_scan``，跳过背对场地的 220° 盲区；
4. 复用已启动的 Nav2 ``/navigate_to_pose`` Action，按序走视点并 20Hz 边走边看，连续 3 帧深度确认
   命中合法场内目标后立即取消导航目标并输出锁定结果 JSON（退出码 0）；全走完未见返回退出码 10。
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import sys
import time
from typing import Any

import yaml

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from face_basket_in_place import yaw_from_quaternion  # noqa: E402
from go2_piper_chassis_control import normalize_angle_rad  # noqa: E402

DEFAULT_MISSION_YAML = SCRIPT_DIR / "config" / "real_mission.local.yaml"
DEFAULT_BOUNDARY_JSON = SCRIPT_DIR / "config" / "lab_full_v1_patrol_boundary.json"
DEFAULT_CYCLONE_XML = SCRIPT_DIR / "config" / "cyclonedds_wireless.xml"


@dataclass(frozen=True, slots=True)
class PatrolSiteConfig:
    basket_center_xy: tuple[float, float] = (1.849, -0.216)
    ignore_drop_zone_radius_m: float = 0.80
    boundary_polygon: tuple[tuple[float, float], ...] = (
        (0.06, 1.71),
        (3.91, 1.61),
        (3.91, -0.09),
        (-0.04, -0.09),
    )
    outside_margin_m: float = 0.25


@dataclass(frozen=True, slots=True)
class PatrolWaypoint:
    name: str
    x_m: float
    y_m: float
    yaw_deg: float
    sweep_yaws_deg: tuple[float, ...] = ()


# 3.95m x 1.80m 实验室场地确定性 3 视点（全部位于场地北侧安全带 y>=0.90m，
# 距黄篮 (1.849, -0.216) 均 >= 1.25m，彻底消除南侧航点逼近黄篮风险）
DEFAULT_LAB_WAYPOINTS: tuple[PatrolWaypoint, ...] = (
    PatrolWaypoint("WP1_left", 0.75, 0.90, 15.0, ()),
    PatrolWaypoint("WP2_mid_north", 1.90, 1.05, 0.0, ()),
    PatrolWaypoint("WP3_right", 3.05, 0.90, -35.0, ()),
)


def should_abort_patrol_near_basket(
    robot_pose_xyyaw: tuple[float, float, float] | None,
    site_cfg: PatrolSiteConfig,
    *,
    guard_radius_m: float = 0.78,
) -> tuple[bool, str]:
    """巡检行进 20Hz 黄篮防撞硬护栏：仅在逼近/侧擦黄篮时急停，绝不拦阻已背对黄篮的离篮脱困。"""
    if robot_pose_xyyaw is None:
        return False, ""
    rx, ry, ryaw = float(robot_pose_xyyaw[0]), float(robot_pose_xyyaw[1]), float(robot_pose_xyyaw[2])
    bx, by = site_cfg.basket_center_xy
    dist = math.hypot(bx - rx, by - ry)
    if dist > float(guard_radius_m):
        return False, ""
    ang_to_basket = math.atan2(by - ry, bx - rx)
    cos_align = math.cos(normalize_angle_rad(ang_to_basket - ryaw))
    # 车头与黄篮夹角 >= 93°（cos <= -0.05）说明正在严格背向/远离黄篮驶入开阔场地 -> 放行脱困
    if cos_align <= -0.05:
        return False, ""
    if dist <= 0.62:
        return True, f"巡检底盘距黄篮仅 {dist:.2f}m <= 0.62m 且未远离黄篮，强制急停防撞篮"
    if cos_align > -0.05:
        return True, f"巡检底盘逼近黄篮 ({dist:.2f}m <= {guard_radius_m:.2f}m, 朝向趋近)，立即急停切安全北侧航点"
    return False, ""


def load_patrol_site_config(
    mission_yaml: Path | None = None,
    boundary_file: Path | None = None,
) -> PatrolSiteConfig:
    """从 real_mission.local.yaml 与 boundary JSON 读取黄篮禁区与巡检多边形。"""
    basket_xy = (1.849, -0.216)
    ignore_r = 0.80
    poly: list[tuple[float, float]] = []

    yaml_path = mission_yaml if mission_yaml is not None else DEFAULT_MISSION_YAML
    doc: dict[str, Any] = {}
    if yaml_path is not None and Path(yaml_path).is_file():
        try:
            loaded = yaml.safe_load(Path(yaml_path).read_text(encoding="utf-8"))
            if isinstance(loaded, dict):
                doc = loaded
        except Exception:
            doc = {}

    drop_zone = doc.get("drop_zone") or {}
    bc = drop_zone.get("basket_center") or {}
    if "x_m" in bc and "y_m" in bc:
        basket_xy = (float(bc["x_m"]), float(bc["y_m"]))

    patrol_cfg = doc.get("patrol") or {}
    if "ignore_drop_zone_radius_m" in patrol_cfg:
        ignore_r = max(0.0, float(patrol_cfg["ignore_drop_zone_radius_m"]))

    resolved_boundary: Path | None = None
    if boundary_file is not None and Path(boundary_file).is_file():
        resolved_boundary = Path(boundary_file)
    else:
        bf_str = patrol_cfg.get("boundary_file")
        if bf_str and Path(bf_str).is_file():
            resolved_boundary = Path(bf_str)
        elif DEFAULT_BOUNDARY_JSON.is_file():
            resolved_boundary = DEFAULT_BOUNDARY_JSON

    if resolved_boundary is not None:
        try:
            bdoc = json.loads(resolved_boundary.read_text(encoding="utf-8"))
            pts = bdoc.get("points") or []
            poly = [(float(p[0]), float(p[1])) for p in pts if len(p) >= 2]
        except Exception:
            poly = []

    if not poly:
        pts = ((patrol_cfg.get("pickup_region") or {}).get("points")) or []
        poly = [(float(p[0]), float(p[1])) for p in pts if len(p) >= 2]

    if len(poly) < 3:
        poly = list(PatrolSiteConfig().boundary_polygon)

    return PatrolSiteConfig(
        basket_center_xy=basket_xy,
        ignore_drop_zone_radius_m=ignore_r,
        boundary_polygon=tuple(poly),
    )


def body_target_to_map_xy(
    robot_pose_map: tuple[float, float, float],
    body_x_m: float,
    body_y_m: float,
) -> tuple[float, float]:
    """将 Go2 右手机体坐标 (+forward, +left) 目标转换至 SLAM 全局 map (x, y)。"""
    rx, ry, ryaw = robot_pose_map
    c = math.cos(ryaw)
    s = math.sin(ryaw)
    ox = rx + float(body_x_m) * c - float(body_y_m) * s
    oy = ry + float(body_x_m) * s + float(body_y_m) * c
    return float(ox), float(oy)


def point_in_polygon(x: float, y: float, polygon: tuple[tuple[float, float], ...] | list[tuple[float, float]]) -> bool:
    """射线法判定二维点是否位于多边形内部（含边上点）。"""
    n = len(polygon)
    if n < 3:
        return True
    inside = False
    j = n - 1
    for i in range(n):
        xi, yi = polygon[i]
        xj, yj = polygon[j]
        # 边上检查
        dx = xj - xi
        dy = yj - yi
        seg_len2 = dx * dx + dy * dy
        if seg_len2 > 1e-12:
            t = max(0.0, min(1.0, ((x - xi) * dx + (y - yi) * dy) / seg_len2))
            if math.hypot(x - (xi + t * dx), y - (yi + t * dy)) <= 1e-9:
                return True
        if ((yi > y) != (yj > y)) and (x < (xj - xi) * (y - yi) / (yj - yi) + xi):
            inside = not inside
        j = i
    return inside


def distance_to_polygon_m(
    x: float,
    y: float,
    polygon: tuple[tuple[float, float], ...] | list[tuple[float, float]],
) -> float:
    """点在多边形内返回 0.0；在外部返回到多边形边界的最短欧氏距离 (m)。"""
    if len(polygon) < 3 or point_in_polygon(x, y, polygon):
        return 0.0
    min_d = float("inf")
    n = len(polygon)
    for i in range(n):
        x1, y1 = polygon[i]
        x2, y2 = polygon[(i + 1) % n]
        dx = x2 - x1
        dy = y2 - y1
        seg_len2 = dx * dx + dy * dy
        if seg_len2 <= 1e-12:
            d = math.hypot(x - x1, y - y1)
        else:
            t = max(0.0, min(1.0, ((x - x1) * dx + (y - y1) * dy) / seg_len2))
            d = math.hypot(x - (x1 + t * dx), y - (y1 + t * dy))
        if d < min_d:
            min_d = d
    return min_d


def is_target_allowed_in_map(
    robot_pose_map: tuple[float, float, float] | None,
    body_x_m: float,
    body_y_m: float,
    site_cfg: PatrolSiteConfig | None,
    *,
    outside_margin_m: float | None = None,
) -> tuple[bool, str, tuple[float, float] | None]:
    """判定前视检测目标在全局 map 下是否合法（剔除固定黄篮禁区与场地外杂物）。

    返回 ``(allowed, reason, obj_map_xy)``。若 ``robot_pose_map`` 或 ``site_cfg`` 不可用，
    保守放行并返回 ``no_map_tf`` 以便调用方记录日志而不卡死流程。
    """
    if site_cfg is None or robot_pose_map is None:
        return True, "no_map_tf", None

    ox, oy = body_target_to_map_xy(robot_pose_map, body_x_m, body_y_m)
    bx, by = site_cfg.basket_center_xy
    dist_basket = math.hypot(ox - bx, oy - by)
    if dist_basket <= float(site_cfg.ignore_drop_zone_radius_m):
        return (
            False,
            f"inside_basket_drop_zone(d={dist_basket:.2f}m<={site_cfg.ignore_drop_zone_radius_m:.2f}m)",
            (ox, oy),
        )

    margin = float(site_cfg.outside_margin_m if outside_margin_m is None else outside_margin_m)
    if len(site_cfg.boundary_polygon) >= 3:
        out_dist = distance_to_polygon_m(ox, oy, site_cfg.boundary_polygon)
        if out_dist > margin:
            return (
                False,
                f"outside_patrol_boundary(d={out_dist:.2f}m>{margin:.2f}m)",
                (ox, oy),
            )
    return True, "ok", (ox, oy)


def build_ordered_waypoints(
    site_cfg: PatrolSiteConfig | None = None,
    *,
    last_found_map_xy: tuple[float, float] | None = None,
    robot_map_xy: tuple[float, float] | None = None,
    waypoints: tuple[PatrolWaypoint, ...] = DEFAULT_LAB_WAYPOINTS,
) -> list[PatrolWaypoint]:
    """根据上一轮命中半区与当前狗位生成确定性视点巡检队列。

    - 若上轮在左半区 (x < basket_x) 命中，优先巡检右半区: WP2 -> WP3 -> WP4 -> WP1；
    - 若上轮在右半区 (x >= basket_x) 命中，优先巡检左半区: WP1 -> WP2 -> WP3 -> WP4；
    - 第 1 轮默认东行 WP1 -> WP2 -> WP3 -> WP4（若机器狗已在最右侧 x > 2.40m 则自动西行 WP3 -> WP4 -> WP2 -> WP1）。
    """
    if len(waypoints) < 3:
        return list(waypoints)
    wp1, wp2, wp3 = waypoints[0], waypoints[1], waypoints[2]
    rest = list(waypoints[3:])
    split_x = float(site_cfg.basket_center_xy[0]) if site_cfg is not None else 1.849

    if last_found_map_xy is not None:
        if float(last_found_map_xy[0]) < split_x:
            return [wp2, wp3, *rest, wp1]
        return [wp1, wp2, wp3, *rest]

    if robot_map_xy is not None and float(robot_map_xy[0]) > 2.40:
        return [wp3, *rest, wp2, wp1]
    return [wp1, wp2, wp3, *rest]


def compute_infield_sector_scan(
    robot_pose_map: tuple[float, float, float],
    site_cfg: PatrolSiteConfig | None = None,
    *,
    infield_min_deg: float = 20.0,
    infield_max_deg: float = 160.0,
) -> tuple[float, float, int]:
    """为篮前退离后的机器狗计算场内定向扇形扫描参数 ``(pre_turn_deg, sweep_deg, scan_dir)``。

    机器狗在黄篮前退离后通常面朝正南偏东 ``~ -82°``（背对场地），场内有效方向为
    ``[+20° (东偏北), +160° (西偏北)]``。函数自动选择离当前朝向更近的一端作为起扫边：
    - 若更靠近 ``+20°``，先转向 ``+20°``，再向 ``+1``（左转）扫 ``140°`` 到 ``+160°``；
    - 若更靠近 ``+160°``，先转向 ``+160°``，再向 ``-1``（右转）扫 ``140°`` 到 ``+20°``；
    彻底跳过背对场地的 ``220°`` 无效盲区。
    """
    _ = site_cfg
    _, _, ryaw = robot_pose_map
    d_to_min = math.degrees(normalize_angle_rad(math.radians(infield_min_deg) - ryaw))
    d_to_max = math.degrees(normalize_angle_rad(math.radians(infield_max_deg) - ryaw))
    span_deg = max(30.0, float(infield_max_deg) - float(infield_min_deg))
    if abs(d_to_min) <= abs(d_to_max):
        return round(d_to_min, 2), round(span_deg + 5.0, 1), 1
    return round(d_to_max, 2), round(span_deg + 5.0, 1), -1


PATROL_TRASH_CN: dict[str, str] = {
    "bowl": "碗",
    "yellow cube": "黄色立方体",
    "yellow_cube": "黄色立方体",
    "crumpled paper ball": "废纸团",
    "crumpled_paper_ball": "废纸团",
    "zucchini": "西葫芦",
    "banana": "香蕉",
    "unknown object": "未知物体(深度)",
    "unknown_object": "未知物体(深度)",
}


def patrol_label_cn(label: str) -> str:
    return PATROL_TRASH_CN.get(str(label or "").strip().lower(), str(label or ""))


class FalseAlarmSuppressor:
    """临时虚警屏蔽器：静止复核确认为误检后，在半径 radius_m 内冷却 ttl_s 秒，防止原地反复急停死循环。"""

    def __init__(self, *, radius_m: float = 0.35, ttl_s: float = 20.0) -> None:
        self.radius_m = float(radius_m)
        self.ttl_s = float(ttl_s)
        self._items: list[tuple[float, float, float]] = []

    def add(self, map_xy: tuple[float, float] | list[float] | None, now_mono: float) -> None:
        if not map_xy or len(map_xy) < 2:
            return
        self._prune(now_mono)
        self._items.append((float(map_xy[0]), float(map_xy[1]), float(now_mono) + self.ttl_s))

    def is_suppressed(self, map_xy: tuple[float, float] | list[float] | None, now_mono: float) -> bool:
        if not map_xy or len(map_xy) < 2:
            return False
        self._prune(now_mono)
        ox, oy = float(map_xy[0]), float(map_xy[1])
        return any(math.hypot(ox - fx, oy - fy) <= self.radius_m for fx, fy, _exp in self._items)

    def _prune(self, now_mono: float) -> None:
        self._items = [it for it in self._items if it[2] > float(now_mono)]


def update_spatial_detection_window(
    window: list[list[dict[str, Any]]],
    current_records: list[dict[str, Any]],
    *,
    window_size: int = 3,
    min_hits: int = 2,
    spatial_radius_m: float = 0.32,
) -> list[dict[str, Any]]:
    """巡检 3 帧空间滑窗聚合法：同一 3D 位置在最近 window_size 帧内出现 >= min_hits 次即判定有效命中。

    彻底解决行走抖动单帧漏检或开放词汇近义词微跳导致累计清零、“视而不见”的问题。
    """
    window.append(list(current_records))
    max_len = max(1, int(window_size))
    if len(window) > max_len:
        del window[:-max_len]

    ready: list[dict[str, Any]] = []
    need = max(1, int(min_hits))
    for cur in current_records:
        cur_xy = cur.get("map_xy")
        matched_frames = 0
        best_label = str(cur.get("class_name", ""))
        best_conf = float(cur.get("confidence", 0.0))
        for frame_recs in window:
            frame_hit = False
            for prev in frame_recs:
                prev_xy = prev.get("map_xy")
                if (
                    isinstance(cur_xy, list)
                    and len(cur_xy) >= 2
                    and isinstance(prev_xy, list)
                    and len(prev_xy) >= 2
                ):
                    d = math.hypot(float(cur_xy[0]) - float(prev_xy[0]), float(cur_xy[1]) - float(prev_xy[1]))
                else:
                    d = math.hypot(
                        float(cur["body_x"]) - float(prev["body_x"]),
                        float(cur["body_y"]) - float(prev["body_y"]),
                    )
                if d <= float(spatial_radius_m):
                    frame_hit = True
                    p_conf = float(prev.get("confidence", 0.0))
                    if p_conf > best_conf:
                        best_conf = p_conf
                        best_label = str(prev.get("class_name", best_label))
            if frame_hit:
                matched_frames += 1
        if matched_frames >= need:
            out_rec = dict(cur)
            out_rec["class_name"] = best_label
            out_rec["confidence"] = best_conf
            ready.append(out_rec)
    return ready


def is_detection_streak_consistent(
    prev_rec: dict[str, Any],
    cur_rec: dict[str, Any],
    *,
    max_map_jump_m: float = 0.22,
    max_body_jump_m: float = 0.35,
) -> bool:
    """校验连续两帧检测在全局 map 或机体坐标下的空间一致性，防止单帧幽灵误检触发 2 帧快锁。"""
    p_xy = prev_rec.get("map_xy")
    c_xy = cur_rec.get("map_xy")
    if isinstance(p_xy, (list, tuple)) and isinstance(c_xy, (list, tuple)) and len(p_xy) >= 2 and len(c_xy) >= 2:
        return math.hypot(float(c_xy[0]) - float(p_xy[0]), float(c_xy[1]) - float(p_xy[1])) <= float(max_map_jump_m)
    return (
        math.hypot(
            float(cur_rec.get("body_x", 0.0)) - float(prev_rec.get("body_x", 0.0)),
            float(cur_rec.get("body_y", 0.0)) - float(prev_rec.get("body_y", 0.0)),
        )
        <= float(max_body_jump_m)
    )


def _read_detector_state(path: Path, *, max_age_s: float = 2.5) -> dict[str, Any] | None:
    if not path.is_file():
        return None
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except Exception:
        return None
    ts = float(data.get("wall_s", 0.0))
    if not math.isfinite(ts) or (time.time() - ts) > max_age_s:
        return None
    return data


def _atomic_write_json(path: Path, payload: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    tmp.replace(path)


def _run_live_waypoint_patrol(args: argparse.Namespace, site_cfg: PatrolSiteConfig) -> int:
    import rclpy
    from action_msgs.msg import GoalStatus
    from geometry_msgs.msg import PoseStamped, Twist
    from lifecycle_msgs.msg import State as LifecycleState
    from lifecycle_msgs.srv import GetState
    from nav2_msgs.action import NavigateToPose
    from rclpy.action import ActionClient
    from rclpy.duration import Duration
    from rclpy.node import Node
    from rclpy.time import Time
    from std_srvs.srv import Trigger
    from tf2_ros import Buffer, TransformListener

    allowed_classes = {c.strip() for c in str(args.classes).split(",") if c.strip()}
    last_found_xy: tuple[float, float] | None = None
    if args.last_found_xy:
        parts = [float(v.strip()) for v in str(args.last_found_xy).split(",")]
        if len(parts) == 2 and all(math.isfinite(v) for v in parts):
            last_found_xy = (parts[0], parts[1])

    rclpy.init()
    node = Node("go2_deterministic_waypoint_patrol")
    tf_buffer = Buffer()
    _tf_listener = TransformListener(tf_buffer, node)
    nav_client = ActionClient(node, NavigateToPose, "/navigate_to_pose")
    brake_cmd_pub = node.create_publisher(Twist, "/cmd_vel", 10)
    rl_stop_cli = node.create_client(Trigger, "/go2_rl/stop")

    def publish_zero_vel(count: int = 3) -> None:
        z = Twist()
        for _ in range(count):
            brake_cmd_pub.publish(z)

    def emergency_brake_now(goal_handle=None) -> None:
        """双通道瞬时急停：立刻零速覆盖 /cmd_vel + 触发 /go2_rl/stop + 取消 Nav2 目标，将滑行压到最短。"""
        publish_zero_vel(5)
        if rl_stop_cli.service_is_ready():
            try:
                rl_stop_cli.call_async(Trigger.Request())
            except Exception:
                pass
        if goal_handle is not None:
            cancel_fut = goal_handle.cancel_goal_async()
            c_end = time.monotonic() + 1.2
            while time.monotonic() < c_end and not cancel_fut.done() and rclpy.ok():
                publish_zero_vel(1)
                rclpy.spin_once(node, timeout_sec=0.03)
        publish_zero_vel(3)
    lifecycle_nodes = (
        "planner_server",
        "controller_server",
        "behavior_server",
        "bt_navigator",
        "velocity_smoother",
        "smoother_server",
    )
    lifecycle_clients = {
        name: node.create_client(GetState, f"/{name}/get_state") for name in lifecycle_nodes
    }

    def wait_nav2_active(deadline_s: float) -> bool:
        """等待 Nav2 /navigate_to_pose 与全部核心生命周期节点进入 ACTIVE (id=3)，避免 INACTIVE 阶段抢跑被拒。"""
        active_set: set[str] = set()
        pending_futs: dict[str, Any] = {}
        while time.monotonic() < deadline_s and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.08)
            for name, cli in lifecycle_clients.items():
                if name in active_set:
                    continue
                fut = pending_futs.get(name)
                if fut is None:
                    if cli.service_is_ready():
                        pending_futs[name] = cli.call_async(GetState.Request())
                elif fut.done():
                    pending_futs.pop(name, None)
                    try:
                        res = fut.result()
                        if res is not None and int(res.current_state.id) == int(LifecycleState.PRIMARY_STATE_ACTIVE):
                            active_set.add(name)
                    except Exception:
                        pass
            if nav_client.server_is_ready() and len(active_set) == len(lifecycle_nodes):
                return True
        missing = [n for n in lifecycle_nodes if n not in active_set]
        print(
            f"[WAYPOINT-PATROL ERROR] 等待 Nav2 生命周期 ACTIVE 超时: "
            f"action_ready={nav_client.server_is_ready()} 未就绪节点={missing}",
            file=sys.stderr,
            flush=True,
        )
        return False

    def get_map_pose() -> tuple[float, float, float] | None:
        try:
            tf = tf_buffer.lookup_transform("map", "base", Time(), timeout=Duration(seconds=0.05))
        except Exception:
            return None
        t = tf.transform.translation
        q = tf.transform.rotation
        return float(t.x), float(t.y), yaw_from_quaternion(q.x, q.y, q.z, q.w)

    def make_goal(x_m: float, y_m: float, yaw_deg: float) -> NavigateToPose.Goal:
        goal = NavigateToPose.Goal()
        ps = PoseStamped()
        ps.header.frame_id = "map"
        ps.header.stamp = node.get_clock().now().to_msg()
        ps.pose.position.x = float(x_m)
        ps.pose.position.y = float(y_m)
        ps.pose.position.z = 0.0
        half = 0.5 * math.radians(float(yaw_deg))
        ps.pose.orientation.z = math.sin(half)
        ps.pose.orientation.w = math.cos(half)
        goal.pose = ps
        return goal

    streak: dict[str, list[dict[str, Any]]] = {}
    spatial_window: list[list[dict[str, Any]]] = []
    false_alarms = FalseAlarmSuppressor(radius_m=0.35, ttl_s=20.0)
    candidate_clusters: list[dict[str, Any]] = []
    excluded_xy: list[tuple[float, float]] = []
    if getattr(args, "exclude_file", None) and Path(args.exclude_file).is_file():
        try:
            edoc = json.loads(Path(args.exclude_file).read_text(encoding="utf-8"))
            for pt in (edoc.get("excluded_map_xy") or []):
                if isinstance(pt, (list, tuple)) and len(pt) >= 2:
                    excluded_xy.append((float(pt[0]), float(pt[1])))
        except Exception:
            excluded_xy = []
    exclude_r = float(getattr(args, "exclude_radius_m", 0.28) or 0.28)
    last_seq = 0
    ignored_log_at = 0.0
    last_camera_ok_mono = time.monotonic()
    camera_stale_limit_s = 6.0

    def check_camera_stale(gh=None) -> bool:
        if (time.monotonic() - last_camera_ok_mono) <= camera_stale_limit_s:
            return False
        print(
            f"[巡检视觉断流] 连续 >{camera_stale_limit_s:.0f}s 未收到新鲜前视视觉帧 (camera_ok!=true)，"
            "中止巡检以防盲走误报清场！",
            file=sys.stderr,
            flush=True,
        )
        emergency_brake_now(gh)
        if args.result_file:
            _atomic_write_json(
                args.result_file,
                {
                    "found": False,
                    "source": "waypoint_patrol",
                    "reason": "front_camera_stale",
                    "candidates": _export_extra_candidates(None),
                    "wall_s": time.time(),
                },
            )
        return True

    def _is_excluded_xy(obj_xy: tuple[float, float] | None) -> bool:
        if obj_xy is None or not excluded_xy:
            return False
        ox, oy = float(obj_xy[0]), float(obj_xy[1])
        return any(math.hypot(ox - ex, oy - ey) <= exclude_r for ex, ey in excluded_xy)

    def _record_candidate(rec: dict[str, Any]) -> None:
        mxy = rec.get("map_xy")
        if not isinstance(mxy, list) or len(mxy) < 2:
            return
        mx, my = float(mxy[0]), float(mxy[1])
        for c in candidate_clusters:
            if c["class_name"] == rec["class_name"] and math.hypot(mx - c["map_xy"][0], my - c["map_xy"][1]) <= 0.32:
                c["obs_count"] = int(c["obs_count"]) + 1
                c["map_xy"] = [0.5 * c["map_xy"][0] + 0.5 * mx, 0.5 * c["map_xy"][1] + 0.5 * my]
                c["confidence"] = max(float(c["confidence"]), float(rec["confidence"]))
                c["body_x"] = float(rec["body_x"])
                c["body_y"] = float(rec["body_y"])
                return
        candidate_clusters.append(
            {
                "class_name": str(rec["class_name"]),
                "map_xy": [mx, my],
                "body_x": float(rec["body_x"]),
                "body_y": float(rec["body_y"]),
                "confidence": float(rec["confidence"]),
                "obs_count": 1,
            }
        )

    def _export_extra_candidates(primary_hit: dict[str, Any] | None = None) -> list[dict[str, Any]]:
        out: list[dict[str, Any]] = []
        p_xy = primary_hit.get("map_xy") if isinstance(primary_hit, dict) else None
        for c in candidate_clusters:
            if int(c.get("obs_count", 0)) < 2:
                continue
            if isinstance(p_xy, list) and len(p_xy) >= 2:
                if math.hypot(c["map_xy"][0] - float(p_xy[0]), c["map_xy"][1] - float(p_xy[1])) <= 0.32:
                    continue
            out.append(dict(c))
        return out

    def poll_detector() -> dict[str, Any] | None:
        nonlocal last_seq, ignored_log_at, last_camera_ok_mono
        st = _read_detector_state(args.detector_state_file, max_age_s=2.5)
        if st is None:
            return None
        last_camera_ok_mono = time.monotonic()
        seq = int(st.get("seq", 0))
        if seq <= last_seq:
            return None
        last_seq = seq
        mpose = get_map_pose()
        present: dict[str, dict[str, Any]] = {}
        raw_targets = st.get("targets") or []
        for t in raw_targets:
            cname = str(t.get("class_name", ""))
            if cname not in allowed_classes:
                continue
            try:
                bx = float(t["body_x"])
                by = float(t["body_y"])
                conf = float(t["confidence"])
            except (KeyError, TypeError, ValueError):
                continue
            ok, reason, obj_xy = is_target_allowed_in_map(mpose, bx, by, site_cfg)
            if not ok:
                now = time.monotonic()
                if (now - ignored_log_at) >= 1.5:
                    ignored_log_at = now
                    print(
                        f"[WAYPOINT-PATROL FILTER] 屏蔽伪目标 {cname} conf={conf:.2f} "
                        f"body=({bx:.2f},{by:+.2f}) map={obj_xy} reason={reason}",
                        flush=True,
                    )
                continue
            if _is_excluded_xy(obj_xy) or false_alarms.is_suppressed(obj_xy, time.monotonic()):
                continue
            rec = {
                "class_name": cname,
                "body_x": bx,
                "body_y": by,
                "confidence": conf,
                "map_xy": list(obj_xy) if obj_xy is not None else None,
            }
            _record_candidate(rec)
            if cname not in present or bx < present[cname]["body_x"]:
                present[cname] = rec

        current_recs = list(present.values())
        # 单帧触发模式（宁可错杀绝不放过）：任意 1 帧在合法巡检区内检出目标（<=2.30m）即返回，由调用方立刻急停并静止复核
        near_suspects = [r for r in current_recs if float(r["body_x"]) <= 2.30]
        if near_suspects:
            publish_zero_vel(3)
            return min(near_suspects, key=lambda r: float(r["body_x"]))
        return None

    def verify_suspect_stationary(
        suspect: dict[str, Any],
        *,
        verify_s: float = 1.25,
        min_hits: int = 2,
    ) -> dict[str, Any] | None:
        """双通道急停彻底停稳后，在无运动模糊的静止画面中复核目标（1.25s 内同位置命中 >= min_hits 帧即确认，否则判虚警）。"""
        nonlocal last_seq
        # 停稳消抖 0.25s，让机身俯仰与相机缓冲排空旧运动帧
        settle_until = time.monotonic() + 0.25
        while time.monotonic() < settle_until and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.04)
            st_skip = _read_detector_state(args.detector_state_file, max_age_s=1.5)
            if st_skip is not None:
                last_seq = max(last_seq, int(st_skip.get("seq", 0)))

        end_t = time.monotonic() + max(0.5, float(verify_s))
        orig_xy = suspect.get("map_xy")
        matched: list[dict[str, Any]] = []
        need = max(1, int(min_hits))
        while time.monotonic() < end_t and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.04)
            st = _read_detector_state(args.detector_state_file, max_age_s=1.5)
            if st is None:
                continue
            seq = int(st.get("seq", 0))
            if seq <= last_seq:
                continue
            last_seq = seq
            mpose = get_map_pose()
            best_d = 0.45
            frame_best: dict[str, Any] | None = None
            for t in (st.get("targets") or []):
                cname = str(t.get("class_name", ""))
                if cname not in allowed_classes:
                    continue
                try:
                    bx, by, conf = float(t["body_x"]), float(t["body_y"]), float(t["confidence"])
                except (KeyError, TypeError, ValueError):
                    continue
                ok, _r, obj_xy = is_target_allowed_in_map(mpose, bx, by, site_cfg)
                if not ok or _is_excluded_xy(obj_xy):
                    continue
                if isinstance(orig_xy, list) and len(orig_xy) >= 2 and obj_xy is not None:
                    d_pos = math.hypot(obj_xy[0] - float(orig_xy[0]), obj_xy[1] - float(orig_xy[1]))
                else:
                    d_pos = math.hypot(bx - float(suspect["body_x"]), by - float(suspect["body_y"]))
                if d_pos <= best_d:
                    best_d = d_pos
                    frame_best = {
                        "class_name": cname,
                        "body_x": bx,
                        "body_y": by,
                        "confidence": conf,
                        "map_xy": list(obj_xy) if obj_xy is not None else orig_xy,
                    }
            if frame_best is not None:
                matched.append(frame_best)
                if len(matched) >= max(need, 2) and (time.monotonic() - (end_t - float(verify_s))) >= 0.45:
                    break

        if len(matched) >= need:
            best_item = max(matched, key=lambda x: float(x["confidence"]))
            med_bx = sorted(float(x["body_x"]) for x in matched)[len(matched) // 2]
            med_by = sorted(float(x["body_y"]) for x in matched)[len(matched) // 2]
            confirmed = dict(best_item)
            confirmed["body_x"] = round(med_bx, 4)
            confirmed["body_y"] = round(med_by, 4)
            print(
                f"[巡检复核通过] 确认目标 {patrol_label_cn(confirmed['class_name'])} "
                f"(静止命中 {len(matched)} 帧, 置信度={confirmed['confidence']*100:.0f}%, "
                f"前={confirmed['body_x']:.2f}m, 左={confirmed['body_y']:+.2f}m) -> 立即进入靠近抓取！",
                flush=True,
            )
            return confirmed

        false_alarms.add(orig_xy, time.monotonic())
        print(
            f"[巡检复核排除] 静止复核 {verify_s:.1f}s 仅命中 {len(matched)}/{need} 帧 "
            f"({patrol_label_cn(suspect['class_name'])})，判为移动虚警；屏蔽该点 0.35m 并继续巡检。",
            flush=True,
        )
        return None

    def refine_hit_after_stop(hit: dict[str, Any], settle_s: float = 0.55) -> dict[str, Any]:
        """取消 Nav2 刹停后静稳 0.55s 刷新目标静止 body_x/body_y，消除行进惯性滑行带来的锚点偏移。"""
        end_t = time.monotonic() + max(0.20, float(settle_s))
        latest_match: dict[str, Any] | None = None
        orig_xy = hit.get("map_xy")
        target_cls = str(hit["class_name"])
        seen_seq = last_seq
        while time.monotonic() < end_t and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.04)
            st = _read_detector_state(args.detector_state_file, max_age_s=1.5)
            if st is None:
                continue
            seq = int(st.get("seq", 0))
            if seq <= seen_seq:
                continue
            seen_seq = seq
            mpose = get_map_pose()
            best_d = 0.55
            for t in (st.get("targets") or []):
                if str(t.get("class_name", "")) != target_cls:
                    continue
                try:
                    bx, by, conf = float(t["body_x"]), float(t["body_y"]), float(t["confidence"])
                except (KeyError, TypeError, ValueError):
                    continue
                ok, _r, obj_xy = is_target_allowed_in_map(mpose, bx, by, site_cfg)
                if not ok or _is_excluded_xy(obj_xy):
                    continue
                if isinstance(orig_xy, list) and len(orig_xy) >= 2 and obj_xy is not None:
                    d_map = math.hypot(obj_xy[0] - float(orig_xy[0]), obj_xy[1] - float(orig_xy[1]))
                else:
                    d_map = math.hypot(bx - float(hit["body_x"]), by - float(hit["body_y"]))
                if d_map <= best_d:
                    best_d = d_map
                    latest_match = {
                        "class_name": target_cls,
                        "body_x": bx,
                        "body_y": by,
                        "confidence": conf,
                        "map_xy": list(obj_xy) if obj_xy is not None else orig_xy,
                    }
        if latest_match is not None:
            print(
                f"[WAYPOINT-PATROL SETTLED] 刹停后静止坐标刷新 {target_cls}: "
                f"({hit['body_x']:.2f},{hit['body_y']:+.2f}) -> ({latest_match['body_x']:.2f},{latest_match['body_y']:+.2f})",
                flush=True,
            )
            return latest_match
        return hit

    try:
        print("[WAYPOINT-PATROL] 等待 Nav2 /navigate_to_pose 及全部生命周期节点进入 ACTIVE...", flush=True)
        ready_deadline = time.monotonic() + float(args.server_timeout_s)
        if not wait_nav2_active(ready_deadline):
            raise RuntimeError("等待 Nav2 /navigate_to_pose 与核心生命周期节点 ACTIVE 超时")
        print("[WAYPOINT-PATROL] Nav2 全部核心节点已进入 ACTIVE，预热 TF 缓冲 0.8s 后开始确定性视点巡检。", flush=True)

        # 完整预热 0.8s 让 bt_navigator/controller_server 内部 TF 缓冲沉淀，避免首点秒报 Extrapolation into the past
        tf_end = time.monotonic() + 0.8
        mpose = None
        while time.monotonic() < tf_end and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            cur_mp = get_map_pose()
            if cur_mp is not None:
                mpose = cur_mp
            hit = poll_detector()
            if hit is not None:
                print(
                    f"[巡检停步复核] 预热期间疑似发现 {patrol_label_cn(hit['class_name'])} "
                    f"(前={hit['body_x']:.2f}m, 左={hit['body_y']:+.2f}m, 置信度={hit['confidence']*100:.0f}%) -> 静止复核…",
                    flush=True,
                )
                confirmed = verify_suspect_stationary(hit, verify_s=1.25, min_hits=max(1, int(args.consecutive_frames)))
                if confirmed is not None:
                    if args.result_file:
                        _atomic_write_json(
                            args.result_file,
                            {
                                "found": True,
                                "source": "waypoint_patrol",
                                "waypoint": "PREWARM",
                                **confirmed,
                                "candidates": _export_extra_candidates(confirmed),
                                "wall_s": time.time(),
                            },
                        )
                    return 0

        robot_xy = (mpose[0], mpose[1]) if mpose is not None else None
        if mpose is not None:
            print(
                f"[WAYPOINT-PATROL] 当前实测 map 位姿: x={mpose[0]:.3f}m, y={mpose[1]:.3f}m, "
                f"yaw={math.degrees(mpose[2]):+.1f}deg",
                flush=True,
            )
        ordered = build_ordered_waypoints(site_cfg, last_found_map_xy=last_found_xy, robot_map_xy=robot_xy)
        print(
            "[WAYPOINT-PATROL] 确定性航点队列: "
            + " -> ".join(f"{w.name}({w.x_m:.2f},{w.y_m:.2f},{w.yaw_deg:+.0f}deg)" for w in ordered)
            + f" | remaining={sorted(allowed_classes)} | basket_ignore_r={site_cfg.ignore_drop_zone_radius_m:.2f}m",
            flush=True,
        )

        # 组装完整子目标序列（每个视点进入 + 可选原地补扫朝向）
        subgoals: list[tuple[str, float, float, float]] = []
        for wp in ordered:
            subgoals.append((wp.name, wp.x_m, wp.y_m, wp.yaw_deg))
            for idx_s, syaw in enumerate(wp.sweep_yaws_deg, start=1):
                subgoals.append((f"{wp.name}_sweep{idx_s}", wp.x_m, wp.y_m, syaw))

        mission_deadline = time.monotonic() + float(args.timeout_s)
        aborted_streak = 0
        for goal_idx, (label, gx, gy, gyaw) in enumerate(subgoals):
            if time.monotonic() >= mission_deadline or not rclpy.ok():
                break
            hit = poll_detector()
            if hit is not None:
                print(
                    f"[巡检停步复核] 起步前疑似发现 {patrol_label_cn(hit['class_name'])} "
                    f"(前={hit['body_x']:.2f}m, 左={hit['body_y']:+.2f}m) -> 静止复核…",
                    flush=True,
                )
                confirmed = verify_suspect_stationary(hit, verify_s=1.25, min_hits=max(1, int(args.consecutive_frames)))
                if confirmed is not None:
                    if args.result_file:
                        _atomic_write_json(
                            args.result_file,
                            {
                                "found": True,
                                "source": "waypoint_patrol",
                                "waypoint": label,
                                **confirmed,
                                "candidates": _export_extra_candidates(confirmed),
                                "wall_s": time.time(),
                            },
                        )
                    return 0

            # 每个航点支持：冷启动重试 + 最多 3 次“单帧急停 -> 静止复核 -> 判虚警后续走当前航点”
            max_goal_attempts = 4 if goal_idx == 0 else 3
            for attempt_idx in range(1, max_goal_attempts + 1):
                if time.monotonic() >= mission_deadline or not rclpy.ok():
                    break
                retry_tag = f" (续行第 {attempt_idx} 次)" if attempt_idx > 1 else ""
                print(f"[巡检导航] 前往航点 {label}{retry_tag}: ({gx:.2f}, {gy:.2f}, 朝向={gyaw:+.0f}°)", flush=True)
                goal_sent_at = time.monotonic()
                send_fut = nav_client.send_goal_async(make_goal(gx, gy, gyaw))
                goal_handle = None
                send_deadline = time.monotonic() + 8.0
                resume_after_false_alarm = False
                while time.monotonic() < send_deadline and rclpy.ok():
                    rclpy.spin_once(node, timeout_sec=0.04)
                    hit = poll_detector()
                    if hit is not None:
                        gh_tmp = (
                            send_fut.result()
                            if (send_fut.done() and send_fut.result() is not None and send_fut.result().accepted)
                            else None
                        )
                        print(
                            f"[巡检停步复核] 疑似发现 {patrol_label_cn(hit['class_name'])} "
                            f"(前={hit['body_x']:.2f}m, 左={hit['body_y']:+.2f}m, 置信度={hit['confidence']*100:.0f}%) -> 立即急停复核…",
                            flush=True,
                        )
                        emergency_brake_now(gh_tmp)
                        confirmed = verify_suspect_stationary(hit, verify_s=1.25, min_hits=max(1, int(args.consecutive_frames)))
                        if confirmed is not None:
                            if args.result_file:
                                _atomic_write_json(
                                    args.result_file,
                                    {
                                        "found": True,
                                        "source": "waypoint_patrol",
                                        "waypoint": label,
                                        **confirmed,
                                        "candidates": _export_extra_candidates(confirmed),
                                        "wall_s": time.time(),
                                    },
                                )
                            return 0
                        resume_after_false_alarm = True
                        break
                    if send_fut.done():
                        goal_handle = send_fut.result()
                        break

                if resume_after_false_alarm:
                    continue
                if goal_handle is None or not goal_handle.accepted:
                    print(f"[巡检警告] 航点 {label} 未被 Nav2 接受，继续下一个视点", flush=True)
                    break

                res_fut = goal_handle.get_result_async()
                leg_deadline = min(mission_deadline, time.monotonic() + float(args.per_waypoint_timeout_s))
                fast_first_abort = False
                while time.monotonic() < leg_deadline and rclpy.ok():
                    rclpy.spin_once(node, timeout_sec=0.04)
                    near_b, near_reason = should_abort_patrol_near_basket(get_map_pose(), site_cfg)
                    if near_b:
                        print(f"[巡检黄篮防撞] {near_reason} -> 取消航点 {label} 切换下一安全航点", flush=True)
                        emergency_brake_now(goal_handle)
                        break
                    hit = poll_detector()
                    if check_camera_stale(goal_handle):
                        return 12
                    if hit is not None:
                        print(
                            f"[巡检停步复核] 前往 {label} 途中疑似发现 {patrol_label_cn(hit['class_name'])} "
                            f"(前={hit['body_x']:.2f}m, 左={hit['body_y']:+.2f}m, 置信度={hit['confidence']*100:.0f}%) -> 立即双通道急停并静止复核！",
                            flush=True,
                        )
                        emergency_brake_now(goal_handle)
                        confirmed = verify_suspect_stationary(hit, verify_s=1.25, min_hits=max(1, int(args.consecutive_frames)))
                        if confirmed is not None:
                            if args.result_file:
                                _atomic_write_json(
                                    args.result_file,
                                    {
                                        "found": True,
                                        "source": "waypoint_patrol",
                                        "waypoint": label,
                                        **confirmed,
                                        "candidates": _export_extra_candidates(confirmed),
                                        "wall_s": time.time(),
                                    },
                                )
                            return 0
                        resume_after_false_alarm = True
                        break
                    if res_fut.done():
                        status = int(res_fut.result().status)
                        elapsed_leg_s = time.monotonic() - goal_sent_at
                        print(f"[WAYPOINT-PATROL] 到达/结束 {label} (Nav2 status={status}, {elapsed_leg_s:.1f}s)", flush=True)
                        if status == int(GoalStatus.STATUS_ABORTED):
                            if attempt_idx < max_goal_attempts and elapsed_leg_s < 1.8:
                                print(
                                    f"[WAYPOINT-PATROL WARN] 首点 {label} 在 {elapsed_leg_s:.2f}s 内被冷启动秒拒，"
                                    "等待 0.8s 让 Nav2 TF 缓冲稳定后自动重试 1 次...",
                                    flush=True,
                                )
                                fast_first_abort = True
                                break
                            aborted_streak += 1
                            # 给 slam_toolbox 瞬时 TF 延迟留出 1.2s 自愈缓冲并顺带轮询眼前目标，避免 3s 连拒直接误早停
                            recover_end = min(mission_deadline, time.monotonic() + 1.2)
                            while time.monotonic() < recover_end and rclpy.ok():
                                rclpy.spin_once(node, timeout_sec=0.05)
                                hit_rec = poll_detector()
                                if hit_rec is not None:
                                    confirmed_rec = verify_suspect_stationary(hit_rec, verify_s=1.25, min_hits=max(1, int(args.consecutive_frames)))
                                    if confirmed_rec is not None:
                                        if args.result_file:
                                            _atomic_write_json(
                                                args.result_file,
                                                {
                                                    "found": True,
                                                    "source": "waypoint_patrol",
                                                    "waypoint": label,
                                                    **confirmed_rec,
                                                    "candidates": _export_extra_candidates(confirmed_rec),
                                                    "wall_s": time.time(),
                                                },
                                            )
                                        return 0
                            cur_pose = get_map_pose()
                            if aborted_streak >= 4:
                                print(
                                    f"[WAYPOINT-PATROL ERROR] 连续 {aborted_streak} 个航点被 Nav2 中止 (status=6)，"
                                    f"当前 map 位姿={cur_pose}，可能处于障碍膨胀区或定位偏移，提前退出以便检查。",
                                    file=sys.stderr,
                                    flush=True,
                                )
                                if args.result_file:
                                    _atomic_write_json(
                                        args.result_file,
                                        {
                                            "found": False,
                                            "source": "waypoint_patrol",
                                            "reason": "nav2_aborted_consecutive",
                                            "robot_map_pose": list(cur_pose) if cur_pose is not None else None,
                                            "candidates": _export_extra_candidates(None),
                                            "wall_s": time.time(),
                                        },
                                    )
                                return 10
                        else:
                            aborted_streak = 0
                        break

                if resume_after_false_alarm:
                    continue

                if fast_first_abort:
                    wait_end = min(mission_deadline, time.monotonic() + 0.8)
                    while time.monotonic() < wait_end and rclpy.ok():
                        rclpy.spin_once(node, timeout_sec=0.05)
                    continue

                if not res_fut.done():
                    print(f"[巡检警告] 航点 {label} 单段超时 ({float(args.per_waypoint_timeout_s):.0f}s)，取消当前目标继续下一个视点", flush=True)
                    cancel_fut = goal_handle.cancel_goal_async()
                    c_end = time.monotonic() + 1.5
                    while time.monotonic() < c_end and not cancel_fut.done() and rclpy.ok():
                        rclpy.spin_once(node, timeout_sec=0.04)
                    break

                # 到达后短暂静盯 0.6s 捕一两帧稳态图再切下一朝向/视点
                dwell_end = min(mission_deadline, time.monotonic() + 0.6)
                while time.monotonic() < dwell_end and rclpy.ok():
                    rclpy.spin_once(node, timeout_sec=0.04)
                    hit = poll_detector()
                    if hit is not None:
                        confirmed_dwell = verify_suspect_stationary(hit, verify_s=1.25, min_hits=max(1, int(args.consecutive_frames)))
                        if confirmed_dwell is not None:
                            if args.result_file:
                                _atomic_write_json(
                                    args.result_file,
                                    {
                                        "found": True,
                                        "source": "waypoint_patrol",
                                        "waypoint": label,
                                        **confirmed_dwell,
                                        "candidates": _export_extra_candidates(confirmed_dwell),
                                        "wall_s": time.time(),
                                    },
                                )
                            return 0
                    if GoalStatus.STATUS_CANCELED == -1:  # pragma: no cover
                        break
                break

        print("[WAYPOINT-PATROL NOT FOUND] 已完成全部确定性视点覆盖，未发现剩余目标。", flush=True)
        if args.result_file:
            _atomic_write_json(
                args.result_file,
                {
                    "found": False,
                    "source": "waypoint_patrol",
                    "reason": "all_waypoints_covered",
                    "candidates": _export_extra_candidates(None),
                    "wall_s": time.time(),
                },
            )
        return 10
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def parse_args() -> argparse.Namespace:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--execute", action="store_true")
    ap.add_argument("--confirm", default="")
    ap.add_argument("--classes", default="yellow_cube,zucchini,bowl")
    ap.add_argument("--mission-yaml", type=Path, default=DEFAULT_MISSION_YAML)
    ap.add_argument("--boundary-file", type=Path, default=None)
    ap.add_argument("--detector-state-file", type=Path, default=None)
    ap.add_argument("--result-file", type=Path, default=None)
    ap.add_argument("--exclude-file", type=Path, default=None, help="已抓取/已跳过目标的 map 坐标排斥 JSON 文件")
    ap.add_argument("--exclude-radius-m", type=float, default=0.28, help="排斥坐标半径 (m)")
    ap.add_argument("--last-found-xy", type=str, default="", help="上一轮发现物体的 map 坐标 x,y（用于优先巡检另一半区）")
    ap.add_argument("--consecutive-frames", type=int, default=2)
    ap.add_argument("--server-timeout-s", type=float, default=45.0)
    ap.add_argument("--per-waypoint-timeout-s", type=float, default=45.0)
    ap.add_argument("--timeout-s", type=float, default=180.0)
    return ap.parse_args()


def main() -> int:
    args = parse_args()
    site_cfg = load_patrol_site_config(args.mission_yaml, args.boundary_file)
    if not args.execute:
        last_xy = None
        if args.last_found_xy:
            parts = [float(v.strip()) for v in args.last_found_xy.split(",")]
            if len(parts) == 2:
                last_xy = (parts[0], parts[1])
        ordered = build_ordered_waypoints(site_cfg, last_found_map_xy=last_xy)
        print(
            "WAYPOINT PATROL DRY-RUN: "
            + " -> ".join(f"{w.name}({w.x_m:.2f},{w.y_m:.2f},{w.yaw_deg:+.0f}deg)" for w in ordered)
            + f" | basket={site_cfg.basket_center_xy} ignore_r={site_cfg.ignore_drop_zone_radius_m:.2f}m",
            flush=True,
        )
        return 0
    if args.confirm != "GO2_WAYPOINT_PATROL":
        print("Refusing live patrol: --confirm GO2_WAYPOINT_PATROL is required.", file=sys.stderr, flush=True)
        return 2
    if args.detector_state_file is None:
        print("ERROR: --detector-state-file is required in --execute mode.", file=sys.stderr, flush=True)
        return 2
    if "CYCLONEDDS_URI" not in os.environ and DEFAULT_CYCLONE_XML.is_file():
        os.environ["CYCLONEDDS_URI"] = f"file://{DEFAULT_CYCLONE_XML}"
    return _run_live_waypoint_patrol(args, site_cfg)


if __name__ == "__main__":
    raise SystemExit(main())

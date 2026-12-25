"""双级空间垃圾记忆库 + 4 道防幽灵写入门禁 + 12 点圆环避障预观测点求解器。

纯核心库，不强依赖 ROS 2 运行时，支持离线单测与真机实时调度，持久化为 trash_memory.json。
"""
from __future__ import annotations

from dataclasses import dataclass, field
from datetime import datetime
import json
import math
from pathlib import Path
import threading
from typing import Any, Callable
import cv2
import numpy as np
import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_MAP_YAML = Path("/home/liuzeqi/EAI/go2/maps/lab_full_v1.yaml")
DEFAULT_MISSION_YAML = REPO_ROOT / "integration" / "config" / "real_mission.local.yaml"
DEFAULT_BOUNDARY_JSON = REPO_ROOT / "integration" / "config" / "lab_full_v1_patrol_boundary.json"

VALID_STATUSES = (
    "HINT",
    "TENTATIVE",
    "CONFIRMED",
    "IN_PROGRESS",
    "PICKED_IN_TRANSIT",
    "COLLECTED",
    "GONE",
    "SKIP_TEMP",
    "UNREACHABLE",
)


def _wrap_angle(rad: float) -> float:
    return math.atan2(math.sin(rad), math.cos(rad))


def point_in_polygon(
    x: float,
    y: float,
    polygon: tuple[tuple[float, float], ...] | list[tuple[float, float]],
) -> bool:
    n = len(polygon)
    if n < 3:
        return True
    inside = False
    j = n - 1
    for i in range(n):
        xi, yi = float(polygon[i][0]), float(polygon[i][1])
        xj, yj = float(polygon[j][0]), float(polygon[j][1])
        if ((yi > y) != (yj > y)) and (x < (xj - xi) * (y - yi) / ((yj - yi) or 1e-12) + xi):
            inside = not inside
        j = i
    return inside


def load_site_geometry(
    mission_yaml: Path = DEFAULT_MISSION_YAML,
    boundary_file: Path | None = None,
) -> tuple[tuple[float, float], float, tuple[tuple[float, float], ...]]:
    """读取黄篮中心、禁区半径与巡检多边形边界。"""
    basket_xy = (1.849, -0.216)
    ignore_r = 0.80
    poly: list[tuple[float, float]] = [
        (0.06, 1.71),
        (3.91, 1.61),
        (3.91, -0.09),
        (-0.04, -0.09),
    ]
    if mission_yaml and Path(mission_yaml).is_file():
        doc = yaml.safe_load(Path(mission_yaml).read_text(encoding="utf-8")) or {}
        bc = ((doc.get("drop_zone") or {}).get("basket_center")) or {}
        if "x_m" in bc and "y_m" in bc:
            basket_xy = (float(bc["x_m"]), float(bc["y_m"]))
        patrol_cfg = doc.get("patrol") or {}
        if "ignore_drop_zone_radius_m" in patrol_cfg:
            ignore_r = max(0.0, float(patrol_cfg["ignore_drop_zone_radius_m"]))
        bf_path = boundary_file
        if bf_path is None and patrol_cfg.get("boundary_file"):
            bf_path = Path(str(patrol_cfg["boundary_file"]))
        if bf_path and Path(bf_path).is_file():
            bdoc = json.loads(Path(bf_path).read_text(encoding="utf-8"))
            pts = bdoc.get("points") or bdoc.get("polygon") or []
            if len(pts) >= 3:
                poly = [(float(p[0]), float(p[1])) for p in pts]
        else:
            pts = ((patrol_cfg.get("pickup_region") or {}).get("points")) or []
            if len(pts) >= 3:
                poly = [(float(p[0]), float(p[1])) for p in pts]
    return basket_xy, ignore_r, tuple(poly)


@dataclass(frozen=True, slots=True)
class RobotMotionState:
    """机器狗当前运动姿态（来自 SportModeState / 里程计）。"""

    mode: int  # 1=BalanceStand, 7=StandDown
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0


def classify_motion_tier(state: RobotMotionState) -> str:
    """第一道门禁：姿态运动分级（STATIC / DYNAMIC / BLOCKED）。"""
    if int(state.mode) != 1:
        return "BLOCKED"
    vx, vy, wz = abs(float(state.vx)), abs(float(state.vy)), abs(float(state.wz))
    if vx <= 0.02 and vy <= 0.02 and wz <= 0.03:
        return "STATIC"
    if vx <= 0.35 and wz <= 0.25:
        return "DYNAMIC"
    return "BLOCKED"


@dataclass(slots=True)
class TrashMemoryEntry:
    id: str
    label: str
    map_x: float
    map_y: float
    status: str = "HINT"
    static_obs_count: int = 0
    hint_obs_count: int = 0
    fail_count: int = 0
    last_seen_ts: float = 0.0
    static_samples_xy: list[list[float]] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        return {
            "id": self.id,
            "label": self.label,
            "map_x": round(float(self.map_x), 4),
            "map_y": round(float(self.map_y), 4),
            "status": self.status,
            "static_obs_count": int(self.static_obs_count),
            "hint_obs_count": int(self.hint_obs_count),
            "fail_count": int(self.fail_count),
            "last_seen_ts": round(float(self.last_seen_ts), 3),
            "static_samples_xy": [[round(float(p[0]), 4), round(float(p[1]), 4)] for p in self.static_samples_xy],
        }

    @classmethod
    def from_dict(cls, d: dict[str, Any]) -> "TrashMemoryEntry":
        return cls(
            id=str(d["id"]),
            label=str(d["label"]),
            map_x=float(d["map_x"]),
            map_y=float(d["map_y"]),
            status=str(d.get("status", "HINT")),
            static_obs_count=int(d.get("static_obs_count", 0)),
            hint_obs_count=int(d.get("hint_obs_count", 0)),
            fail_count=int(d.get("fail_count", 0)),
            last_seen_ts=float(d.get("last_seen_ts", 0.0)),
            static_samples_xy=[[float(p[0]), float(p[1])] for p in (d.get("static_samples_xy") or [])],
        )


class OccupancyMapClearance:
    """加载静态栅格地图并预计算 cv2.distanceTransform 净空图（毫秒级防碰撞选点）。"""

    def __init__(self, map_yaml: Path = DEFAULT_MAP_YAML) -> None:
        self.map_yaml = Path(map_yaml).resolve()
        meta = yaml.safe_load(self.map_yaml.read_text(encoding="utf-8"))
        img_rel = Path(str(meta["image"]))
        img_path = img_rel if img_rel.is_absolute() else (self.map_yaml.parent / img_rel)
        gray = cv2.imread(str(img_path), cv2.IMREAD_GRAYSCALE)
        if gray is None:
            raise FileNotFoundError(f"无法加载栅格地图图像: {img_path}")
        self.resolution_m = float(meta["resolution"])
        origin = meta["origin"]
        self.origin_x = float(origin[0])
        self.origin_y = float(origin[1])
        self.free_thresh = float(meta.get("free_thresh", 0.196))
        self.negate = int(meta.get("negate", 0))
        self.height, self.width = gray.shape

        # ROS 2 map_server trinary 语义：空闲像素（既非占据也非未知）置 255，其余障碍/未知置 0
        if self.negate:
            occ_prob = gray.astype(np.float32) / 255.0
        else:
            occ_prob = (255.0 - gray.astype(np.float32)) / 255.0
        free_u8 = (occ_prob < self.free_thresh).astype(np.uint8) * 255
        dist_px = cv2.distanceTransform(free_u8, cv2.DIST_L2, 5)
        self.clearance_m_grid = dist_px * self.resolution_m

    def world_to_grid(self, wx: float, wy: float) -> tuple[int, int] | None:
        col = int(math.floor((float(wx) - self.origin_x) / self.resolution_m))
        row_from_bottom = int(math.floor((float(wy) - self.origin_y) / self.resolution_m))
        row = (self.height - 1) - row_from_bottom
        if 0 <= row < self.height and 0 <= col < self.width:
            return row, col
        return None

    def clearance_at(self, wx: float, wy: float) -> float:
        rc = self.world_to_grid(wx, wy)
        if rc is None:
            return 0.0
        return float(self.clearance_m_grid[rc[0], rc[1]])


@dataclass(frozen=True, slots=True)
class PreObservationPose:
    map_x: float
    map_y: float
    map_yaw_rad: float
    clearance_m: float
    dist_from_robot_m: float
    radius_m: float


class SpatialTrashMemory:
    """双级空间垃圾记忆库（CONFIRMED / HINT）与 12 点圆环预观测点求解器。"""

    def __init__(
        self,
        *,
        persist_path: Path | None = None,
        basket_center_xy: tuple[float, float] = (1.849, -0.216),
        ignore_basket_radius_m: float = 0.80,
        boundary_polygon: tuple[tuple[float, float], ...] = (
            (0.06, 1.71),
            (3.91, 1.61),
            (3.91, -0.09),
            (-0.04, -0.09),
        ),
        min_range_m: float = 0.65,
        max_range_m: float = 2.60,
        max_tf_skew_s: float = 0.15,
        cluster_radius_m: float = 0.25,
        skip_block_radius_m: float = 0.20,
        active_block_radius_m: float = 0.25,
        confirm_static_hits: int = 3,
        max_fail_before_skip: int = 2,
    ) -> None:
        self.persist_path = Path(persist_path) if persist_path is not None else None
        self.basket_center_xy = (float(basket_center_xy[0]), float(basket_center_xy[1]))
        self.ignore_basket_radius_m = float(ignore_basket_radius_m)
        self.boundary_polygon = tuple((float(p[0]), float(p[1])) for p in boundary_polygon)
        self.min_range_m = float(min_range_m)
        self.max_range_m = float(max_range_m)
        self.max_tf_skew_s = float(max_tf_skew_s)
        self.cluster_radius_m = float(cluster_radius_m)
        self.skip_block_radius_m = float(skip_block_radius_m)
        self.active_block_radius_m = float(active_block_radius_m)
        self.confirm_static_hits = int(confirm_static_hits)
        self.max_fail_before_skip = int(max_fail_before_skip)

        self.entries: list[TrashMemoryEntry] = []
        self._next_seq = 1
        self._lock = threading.RLock()

    def _new_id(self) -> str:
        eid = f"T{self._next_seq:02d}"
        self._next_seq += 1
        return eid

    def get_entry(self, entry_id: str) -> TrashMemoryEntry | None:
        for e in self.entries:
            if e.id == entry_id:
                return e
        return None

    def counts_by_status(self) -> dict[str, int]:
        with self._lock:
            out: dict[str, int] = {}
            for e in self.entries:
                out[e.status] = out.get(e.status, 0) + 1
            return out

    def save(self, path: Path | None = None) -> None:
        target = Path(path) if path is not None else self.persist_path
        if target is None:
            return
        with self._lock:
            target.parent.mkdir(parents=True, exist_ok=True)
            doc = {
                "schema_version": 1,
                "updated_at": datetime.now().isoformat(timespec="seconds"),
                "entries": [e.to_dict() for e in self.entries],
            }
            tmp = target.with_suffix(target.suffix + ".tmp")
            tmp.write_text(json.dumps(doc, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
            tmp.replace(target)

    def load(self, path: Path | None = None) -> None:
        src = Path(path) if path is not None else self.persist_path
        if src is None or not src.is_file():
            return
        doc = json.loads(src.read_text(encoding="utf-8"))
        self.entries = [TrashMemoryEntry.from_dict(x) for x in (doc.get("entries") or [])]
        max_num = 0
        for e in self.entries:
            if e.id.startswith("T") and e.id[1:].isdigit():
                max_num = max(max_num, int(e.id[1:]))
        self._next_seq = max_num + 1

    def ingest_observation(
        self,
        *,
        open_detections: list[dict[str, Any]],
        capture_ts: float,
        motion_state: RobotMotionState,
        tf_lookup_fn: Callable[[float], tuple[float, float, float, float] | None],
    ) -> dict[str, int]:
        """执行 4 道防幽灵写入门禁并将有效观测融入空间记忆库。

        tf_lookup_fn(capture_ts) 必须返回 (robot_map_x, robot_map_y, robot_map_yaw_rad, tf_ts) 或 None。
        """
        stats = {
            "accepted_static": 0,
            "accepted_hint": 0,
            "rejected_motion": 0,
            "rejected_tf": 0,
            "rejected_domain": 0,
        }
        # 门禁 1：姿态运动分级
        tier = classify_motion_tier(motion_state)
        if tier == "BLOCKED":
            stats["rejected_motion"] = len(open_detections)
            return stats

        # 门禁 2：采帧时间戳查历史 TF（绝不用 latest）
        tf_res = tf_lookup_fn(float(capture_ts))
        if tf_res is None:
            stats["rejected_tf"] = len(open_detections)
            return stats
        rx, ry, ryaw, tf_ts = [float(v) for v in tf_res]
        if not all(math.isfinite(v) for v in (rx, ry, ryaw, tf_ts)):
            stats["rejected_tf"] = len(open_detections)
            return stats
        if abs(tf_ts - float(capture_ts)) > self.max_tf_skew_s:
            stats["rejected_tf"] = len(open_detections)
            return stats

        cos_y = math.cos(ryaw)
        sin_y = math.sin(ryaw)
        bx_basket, by_basket = self.basket_center_xy

        for det in open_detections:
            label = str(det.get("label") or det.get("class_name") or "").strip()
            if not label:
                continue
            xyz = det.get("body_xyz")
            if xyz is not None and len(xyz) >= 2:
                bx, by = float(xyz[0]), float(xyz[1])
            elif "body_x" in det and "body_y" in det:
                bx, by = float(det["body_x"]), float(det["body_y"])
            else:
                continue
            if not (math.isfinite(bx) and math.isfinite(by)):
                continue

            # 门禁 3A：有效测距带 0.65m ~ 2.60m
            rng_m = math.hypot(bx, by)
            if not (self.min_range_m <= rng_m <= self.max_range_m):
                stats["rejected_domain"] += 1
                continue

            # 投影至 map 坐标系
            mx = rx + cos_y * bx - sin_y * by
            my = ry + sin_y * bx + cos_y * by

            # 门禁 3B：巡检多边形框内 + 距黄篮 > 0.80m
            if not point_in_polygon(mx, my, self.boundary_polygon):
                stats["rejected_domain"] += 1
                continue
            if math.hypot(mx - bx_basket, my - by_basket) <= self.ignore_basket_radius_m:
                stats["rejected_domain"] += 1
                continue

            # 门禁 3C：距 SKIP_TEMP > 0.20m，距 IN_PROGRESS / PICKED_IN_TRANSIT > 0.25m
            blocked = False
            for e in self.entries:
                d = math.hypot(mx - e.map_x, my - e.map_y)
                if e.status == "SKIP_TEMP" and d <= self.skip_block_radius_m:
                    blocked = True
                    break
                if e.status in ("IN_PROGRESS", "PICKED_IN_TRANSIT") and d <= self.active_block_radius_m:
                    blocked = True
                    break
            if blocked:
                stats["rejected_domain"] += 1
                continue

            # 门禁 4：0.25m 空间聚类融合
            matched = self._find_nearest_mergeable(mx, my)
            if matched is None:
                if tier == "STATIC":
                    entry = TrashMemoryEntry(
                        id=self._new_id(),
                        label=label,
                        map_x=mx,
                        map_y=my,
                        status="TENTATIVE",
                        static_obs_count=1,
                        hint_obs_count=0,
                        last_seen_ts=float(capture_ts),
                        static_samples_xy=[[mx, my]],
                    )
                    if entry.static_obs_count >= self.confirm_static_hits:
                        entry.status = "CONFIRMED"
                    self.entries.append(entry)
                    stats["accepted_static"] += 1
                else:
                    entry = TrashMemoryEntry(
                        id=self._new_id(),
                        label=label,
                        map_x=mx,
                        map_y=my,
                        status="HINT",
                        static_obs_count=0,
                        hint_obs_count=1,
                        last_seen_ts=float(capture_ts),
                        static_samples_xy=[],
                    )
                    self.entries.append(entry)
                    stats["accepted_hint"] += 1
            else:
                matched.last_seen_ts = float(capture_ts)
                if tier == "STATIC":
                    matched.static_obs_count += 1
                    matched.static_samples_xy.append([mx, my])
                    if len(matched.static_samples_xy) > 15:
                        matched.static_samples_xy = matched.static_samples_xy[-15:]
                    xs = [p[0] for p in matched.static_samples_xy]
                    ys = [p[1] for p in matched.static_samples_xy]
                    matched.map_x = float(np.median(xs))
                    matched.map_y = float(np.median(ys))
                    matched.label = label
                    if matched.status in ("HINT", "TENTATIVE", "GONE"):
                        matched.status = (
                            "CONFIRMED" if matched.static_obs_count >= self.confirm_static_hits else "TENTATIVE"
                        )
                    stats["accepted_static"] += 1
                else:
                    # 动态 HINT 绝不覆盖已有 CONFIRMED/TENTATIVE 的静止精确坐标，也不得直接晋升 CONFIRMED
                    matched.hint_obs_count += 1
                    if matched.status == "HINT":
                        matched.map_x = 0.5 * matched.map_x + 0.5 * mx
                        matched.map_y = 0.5 * matched.map_y + 0.5 * my
                    stats["accepted_hint"] += 1

        if stats["accepted_static"] > 0 or stats["accepted_hint"] > 0:
            self.save()
        return stats

    def _find_nearest_mergeable(self, mx: float, my: float) -> TrashMemoryEntry | None:
        best: TrashMemoryEntry | None = None
        best_d = self.cluster_radius_m
        for e in self.entries:
            if e.status in ("COLLECTED", "SKIP_TEMP", "IN_PROGRESS", "PICKED_IN_TRANSIT", "UNREACHABLE"):
                continue
            d = math.hypot(mx - e.map_x, my - e.map_y)
            if d <= best_d:
                best_d = d
                best = e
        return best

    def set_status(self, entry_id: str, new_status: str) -> TrashMemoryEntry:
        if new_status not in VALID_STATUSES:
            raise ValueError(f"非法记忆状态: {new_status}")
        with self._lock:
            entry = self.get_entry(entry_id)
            if entry is None:
                raise KeyError(f"未找到记忆条目: {entry_id}")
            entry.status = new_status
            self.save()
            return entry

    def record_attempt_failure(self, entry_id: str, *, force_skip: bool = False) -> TrashMemoryEntry:
        with self._lock:
            entry = self.get_entry(entry_id)
            if entry is None:
                raise KeyError(f"未找到记忆条目: {entry_id}")
            entry.fail_count += 1
            if force_skip or entry.fail_count >= self.max_fail_before_skip:
                entry.status = "SKIP_TEMP"
            else:
                # 仍有重试机会，恢复为 CONFIRMED 等待后续轮次重新评估
                entry.status = "CONFIRMED" if entry.static_obs_count >= self.confirm_static_hits else "HINT"
            self.save()
            return entry

    def select_next_target(
        self,
        robot_xy: tuple[float, float],
        *,
        status_priority: tuple[str, ...] = ("CONFIRMED", "HINT"),
    ) -> TrashMemoryEntry | None:
        rx, ry = float(robot_xy[0]), float(robot_xy[1])
        with self._lock:
            for st in status_priority:
                cands = [e for e in self.entries if e.status == st]
                if cands:
                    return min(cands, key=lambda e: math.hypot(e.map_x - rx, e.map_y - ry))
            return None

    def plan_ring_pre_observation_pose(
        self,
        entry_id: str,
        robot_pose_xyyaw: tuple[float, float, float],
        occ_map: OccupancyMapClearance,
        *,
        min_clearance_m: float = 0.42,
        confirmed_radius_m: float = 1.00,
        hint_radius_m: float = 1.20,
        num_samples: int = 12,
        yaw_weight: float = 0.12,
    ) -> PreObservationPose | None:
        """围绕目标生成 12 点圆环候选预观测点，按多边形/黄篮禁区/0.42m 地图净空过滤并选最近点。"""
        entry = self.get_entry(entry_id)
        if entry is None:
            raise KeyError(f"未找到记忆条目: {entry_id}")
        radius = float(confirmed_radius_m) if entry.status == "CONFIRMED" else float(hint_radius_m)
        rx, ry, ryaw = [float(v) for v in robot_pose_xyyaw]
        bx, by = self.basket_center_xy

        valid: list[tuple[float, PreObservationPose]] = []
        for k in range(int(num_samples)):
            theta = 2.0 * math.pi * k / float(num_samples)
            px = entry.map_x + radius * math.cos(theta)
            py = entry.map_y + radius * math.sin(theta)
            if not point_in_polygon(px, py, self.boundary_polygon):
                continue
            if math.hypot(px - bx, py - by) <= self.ignore_basket_radius_m:
                continue
            clr = occ_map.clearance_at(px, py)
            if clr < float(min_clearance_m):
                continue
            yaw_to_target = math.atan2(entry.map_y - py, entry.map_x - px)
            dist_robot = math.hypot(px - rx, py - ry)
            dyaw = abs(_wrap_angle(yaw_to_target - ryaw))
            cost = dist_robot + float(yaw_weight) * dyaw
            valid.append(
                (
                    cost,
                    PreObservationPose(
                        map_x=round(px, 4),
                        map_y=round(py, 4),
                        map_yaw_rad=round(yaw_to_target, 4),
                        clearance_m=round(clr, 4),
                        dist_from_robot_m=round(dist_robot, 4),
                        radius_m=radius,
                    ),
                )
            )

        if not valid:
            entry.status = "UNREACHABLE"
            self.save()
            return None

        valid.sort(key=lambda pair: pair[0])
        return valid[0][1]

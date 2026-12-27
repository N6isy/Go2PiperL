"""方案 B 三观察站 360° 无盲区巡检控制器（PatrolController）全工况物理闭环仿真单测。"""
from __future__ import annotations

import json
import math
from pathlib import Path
import subprocess
import sys
import time

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT))
sys.path.insert(0, str(REPO_ROOT / "integration"))

import patrol_controller as pc  # noqa: E402
from go2_piper_chassis_control import normalize_angle_rad  # noqa: E402
from patrol_waypoint_runner import PatrolSiteConfig, load_patrol_site_config, point_in_polygon  # noqa: E402


class _ClearMap:
    def clearance_at(self, _x: float, _y: float) -> float:
        return 0.80


class _WallMap:
    def clearance_at(self, x: float, _y: float) -> float:
        return 0.10 if 1.40 <= x <= 1.60 else 0.80


class _PatrolSimWorld:
    """带前置 D435i 40.34° (0.38~1.25m, ±26°) 真实视野截断与刹停滑行的巡检仿真世界。"""

    def __init__(
        self,
        *,
        start_pose: tuple[float, float, float],
        objects: list[tuple[str, float, float]],  # [(label, map_x, map_y), ...]
        r_min_m: float = 0.38,
        r_max_m: float = 1.25,
        hfov_half_deg: float = 26.0,
        spin_stop_coast_deg: float = 4.0,
        one_shot_false_alarm: tuple[str, float, float] | None = None,
        dynamic_lidar_at_x: tuple[float, float] | None = None,
        camera_dead: bool = False,
        only_trigger_at_exit_edge: bool = False,
    ) -> None:
        self.rx, self.ry, self.ryaw = float(start_pose[0]), float(start_pose[1]), float(start_pose[2])
        self.objects = list(objects)
        self.r_min_m = float(r_min_m)
        self.r_max_m = float(r_max_m)
        self.hfov_half_deg = float(hfov_half_deg)
        self.spin_stop_coast_deg = float(spin_stop_coast_deg)
        self.one_shot_false_alarm = one_shot_false_alarm
        self._false_alarm_fired = False
        self.dynamic_lidar_at_x = dynamic_lidar_at_x
        self.camera_dead = bool(camera_dead)
        self.only_trigger_at_exit_edge = bool(only_trigger_at_exit_edge)
        self._edge_triggered_once = False
        self.last_vx = 0.0
        self.last_wz = 0.0
        self.seq = 0
        self.turn_exec_calls: list[float] = []

    def step(self, vx: float, wz: float, dt: float = 0.08) -> None:
        self.rx += float(vx) * math.cos(self.ryaw) * dt
        self.ry += float(vx) * math.sin(self.ryaw) * dt
        self.ryaw = normalize_angle_rad(self.ryaw + float(wz) * dt)

    def stop_coast(self) -> None:
        if abs(self.last_wz) > 0.05:
            sign = 1.0 if self.last_wz > 0.0 else -1.0
            self.ryaw = normalize_angle_rad(self.ryaw + sign * math.radians(self.spin_stop_coast_deg))
        self.last_vx = 0.0
        self.last_wz = 0.0

    def read_state(self, _max_age_s: float = 2.5) -> dict | None:
        if self.camera_dead:
            return None
        self.seq += 1
        targets = []
        c, s = math.cos(self.ryaw), math.sin(self.ryaw)
        for lbl, ox, oy in self.objects:
            dx, dy = ox - self.rx, oy - self.ry
            bx = dx * c + dy * s
            by = -dx * s + dy * c
            dist = math.hypot(bx, by)
            # bearing > 0 表示目标在右侧（by < 0）
            brg_deg = math.degrees(math.atan2(-by, max(bx, 1e-6)))
            if bx > 0.35 and self.r_min_m <= dist <= self.r_max_m and abs(brg_deg) <= self.hfov_half_deg:
                if self.only_trigger_at_exit_edge and not self._edge_triggered_once:
                    if brg_deg < 19.0:
                        continue
                    self._edge_triggered_once = True
                targets.append(
                    {
                        "class_name": lbl,
                        "body_x": bx,
                        "body_y": by,
                        "bearing_deg": brg_deg,
                        "confidence": 0.88,
                    }
                )
        # 可选单帧瞬间虚警（只在移动/旋转中闪现 1 帧，停稳后消失）
        if (
            self.one_shot_false_alarm is not None
            and not self._false_alarm_fired
            and (abs(self.last_vx) > 0.05 or abs(self.last_wz) > 0.05)
        ):
            self._false_alarm_fired = True
            flbl, fbx, fby = self.one_shot_false_alarm
            targets.append(
                {
                    "class_name": flbl,
                    "body_x": fbx,
                    "body_y": fby,
                    "bearing_deg": math.degrees(math.atan2(-fby, max(fbx, 0.1))),
                    "confidence": 0.65,
                }
            )
        return {"seq": self.seq, "wall_s": time.time(), "camera_ok": True, "targets": targets}


class _PatrolSimNode:
    def __init__(self, world: _PatrolSimWorld) -> None:
        self.world = world

    def is_ok(self) -> bool:
        return True

    def _check_rl_active_or_abort(self) -> bool:
        return True

    def publish_vel(self, vx: float, _vy: float, wz: float) -> None:
        if abs(vx) < 1e-4 and abs(wz) < 1e-4:
            self.world.stop_coast()
        else:
            self.world.last_vx = float(vx)
            self.world.last_wz = float(wz)

    def spin_once(self, timeout_sec: float = 0.03) -> None:
        if abs(self.world.last_vx) > 1e-4 or abs(self.world.last_wz) > 1e-4:
            self.world.step(self.world.last_vx, self.world.last_wz, dt=0.08)
        time.sleep(0.002)

    def stop_and_settle(self, timeout_s: float = 1.0) -> bool:
        self.world.stop_coast()
        return True

    def lookup_xyyaw(self, _parent: str) -> tuple[float, float, float]:
        return (self.world.rx, self.world.ry, self.world.ryaw)

    def wait_xyyaw(self, parent: str, timeout_s: float = 3.0) -> tuple[float, float, float]:
        return self.lookup_xyyaw(parent)

    def front_lidar_min_m(self, max_age_s: float = 0.8) -> float | None:
        if self.world.dynamic_lidar_at_x is not None:
            lo, hi = self.world.dynamic_lidar_at_x
            if lo <= self.world.rx <= hi:
                return 0.34
        return 2.5

    def execute_turn_deg(self, delta_deg: float) -> tuple[bool, str]:
        self.world.turn_exec_calls.append(float(delta_deg))
        self.world.ryaw = normalize_angle_rad(self.world.ryaw + math.radians(float(delta_deg)))
        return True, f"rl_turn actual={delta_deg:+.1f}/{delta_deg:+.1f}deg"


def _fast_cfg(**overrides) -> pc.PatrolControllerConfig:
    base = dict(
        verify_settle_s=0.01,
        verify_duration_s=0.08,
        verify_min_hits=2,
        camera_stale_limit_s=0.15,
        per_leg_timeout_s=15.0,
        per_spin_timeout_s=15.0,
        max_runtime_s=30.0,
    )
    base.update(overrides)
    return pc.PatrolControllerConfig(**base)


def test_scheme_b_mathematical_coverage_is_100_percent():
    """在真实场地多边形 + 5cm 网格 + D435i 清晰区 (0.38~1.25m, ±26°) 上硬校验方案 B 覆盖率 >= 99.8%。"""
    site = load_patrol_site_config()
    bx, by = site.basket_center_xy
    pts = [
        (x, y)
        for x in np.arange(-0.05, 3.95, 0.05)
        for y in np.arange(-0.10, 1.75, 0.05)
        if point_in_polygon(x, y, site.boundary_polygon) and math.hypot(x - bx, y - by) > site.ignore_drop_zone_radius_m
    ]
    pts_arr = np.array(pts)
    vis = np.zeros(len(pts_arr), dtype=bool)
    path = [(1.85, 0.45)] + [(s.x_m, s.y_m) for s in pc.SCHEME_B_STATIONS]
    poses = []
    for i in range(len(path) - 1):
        x0, y0 = path[i]
        x1, y1 = path[i + 1]
        yaw = math.atan2(y1 - y0, x1 - x0)
        for k in range(21):
            poses.append((x0 + (x1 - x0) * k / 20.0, y0 + (y1 - y0) * k / 20.0, yaw))
    for s in pc.SCHEME_B_STATIONS:
        for deg in range(0, 360, 10):
            poses.append((s.x_m, s.y_m, math.radians(deg)))
    for rx, ry, ryaw in poses:
        dx, dy = pts_arr[:, 0] - rx, pts_arr[:, 1] - ry
        c, s = math.cos(ryaw), math.sin(ryaw)
        lx, ly = dx * c + dy * s, -dx * s + dy * c
        d = np.hypot(lx, ly)
        ang = np.abs(np.arctan2(ly, np.maximum(lx, 1e-6)))
        vis |= (lx > 0.35) & (d >= 0.38) & (d <= 1.25) & (ang <= math.radians(26.0))
    assert float(vis.mean()) >= 0.998


def test_scheme_b_finds_objects_hidden_in_extreme_southwest_and_southeast_corners(tmp_path: Path):
    """验证旧版必漏的极偏僻西南角 (0.25, 0.05) 与东南角 (3.65, 0.05) 均被方案 B 精准捕获。"""
    site = load_patrol_site_config()
    allowed = {"yellow cube", "banana", "bowl"}

    for corner_name, obj_xy in (("西南极角", (0.25, 0.05)), ("东南极角", (3.65, 0.05))):
        w = _PatrolSimWorld(start_pose=(1.85, 0.50, math.radians(90.0)), objects=[("yellow cube", obj_xy[0], obj_xy[1])])
        res_f = tmp_path / f"{corner_name}.json"
        ctrl = pc.PatrolController(
            _PatrolSimNode(w), site, allowed, occ_map=_ClearMap(), state_reader=w.read_state,
            result_file=res_f, cfg=_fast_cfg(),
        )
        rc = ctrl.run()
        assert rc == 0, f"{corner_name} 未命中: {ctrl.last_result}"
        doc = json.loads(res_f.read_text(encoding="utf-8"))
        assert doc["found"] is True and doc["class_name"] == "yellow cube"
        assert math.hypot(doc["map_xy"][0] - obj_xy[0], doc["map_xy"][1] - obj_xy[1]) < 0.25


def test_scheme_b_rejects_false_alarm_and_continues_to_find_real_target():
    """环视途中突发单帧虚警 -> 急停复核排除并屏蔽，随后无缝续转找到真实目标。"""
    site = load_patrol_site_config()
    w = _PatrolSimWorld(
        start_pose=(0.80, 0.82, 0.0),
        objects=[("banana", 0.30, 0.20)],
        one_shot_false_alarm=("bowl", 0.90, 0.0),
    )
    ctrl = pc.PatrolController(
        _PatrolSimNode(w), site, {"bowl", "banana"}, occ_map=_ClearMap(), state_reader=w.read_state, cfg=_fast_cfg(),
    )
    rc = ctrl.run()
    assert rc == 0
    assert ctrl.last_result["class_name"] == "banana"


def test_scheme_b_edge_exit_recenter_catches_slipped_real_target():
    """左转在右出画边缘 (+20°) 急停后因惯性 (+8.5°) 滑出画幅 -> 自动反向微回 -12° 稳稳接住真目标。"""
    site = load_patrol_site_config()
    # (1.35, 1.35) 距 ST1_west (0.80, 0.82) 约 0.76m、方位角 +43.9°，距黄篮 1.64m 完全合法；
    # 初始朝向 +35°（不在右边缘），开始逆时针左转后走到 +63°（物体落右边缘 +19°）触发急停并滑出画幅 (+27.5° > 26°)
    w = _PatrolSimWorld(
        start_pose=(0.80, 0.82, math.radians(35.0)),
        objects=[("yellow cube", 1.35, 1.35)],
        spin_stop_coast_deg=8.5,
        only_trigger_at_exit_edge=True,
    )
    ctrl = pc.PatrolController(
        _PatrolSimNode(w), site, {"yellow cube"}, occ_map=_ClearMap(), state_reader=w.read_state, cfg=_fast_cfg(),
    )
    rc = ctrl.run()
    assert rc == 0
    assert any(d < -5.0 for d in w.turn_exec_calls), "应触发反向微回接住边缘目标"


def test_scheme_b_ignores_basket_and_excluded_items_then_completes_all_3_stations():
    """黄篮内物体与已排除坐标必须屏蔽；空场走完 3 站 360° 返回 10 确认清场。"""
    site = load_patrol_site_config()
    w = _PatrolSimWorld(
        start_pose=(0.80, 0.82, 0.0),
        objects=[
            ("yellow cube", 1.85, -0.15),  # 黄篮内 -> 必须屏蔽
            ("bowl", 2.00, 1.40),          # 已排除坐标 -> 必须屏蔽
        ],
    )
    ctrl = pc.PatrolController(
        _PatrolSimNode(w), site, {"yellow cube", "bowl"},
        occ_map=_ClearMap(), state_reader=w.read_state,
        excluded_xy=[(2.00, 1.40)],
        cfg=_fast_cfg(),
    )
    rc = ctrl.run()
    assert rc == 10
    assert set(ctrl.visited_stations) == {"ST1_west", "ST2_mid", "ST3_east"}
    assert ctrl.last_result["reason"] == "all_3_stations_360_covered"


def test_scheme_b_bridges_around_basket_and_falls_back_to_nav2_on_obstacles():
    """跨黄篮自动经中北桥接点绕篮；遇静态墙或动态激光近障返回 20 交 Nav2 绕行；相机断流返回 12。"""
    site = load_patrol_site_config()
    ok, legs, _ = pc.plan_station_transit_legs((0.60, 0.05), (3.10, 0.20), _ClearMap(), site)
    assert ok is True and len(legs) == 2 and legs[0] == (1.95, 0.92)

    # 静态墙阻挡 -> 20
    w_wall = _PatrolSimWorld(start_pose=(0.80, 0.82, 0.0), objects=[])
    ctrl_wall = pc.PatrolController(
        _PatrolSimNode(w_wall), site, {"bowl"}, occ_map=_WallMap(), state_reader=w_wall.read_state, cfg=_fast_cfg(),
    )
    assert ctrl_wall.run() == 20

    # 动态激光前障 -> 20
    w_dyn = _PatrolSimWorld(start_pose=(0.80, 0.82, 0.0), objects=[], dynamic_lidar_at_x=(1.10, 1.40))
    ctrl_dyn = pc.PatrolController(
        _PatrolSimNode(w_dyn), site, {"bowl"}, occ_map=_ClearMap(), state_reader=w_dyn.read_state, cfg=_fast_cfg(),
    )
    assert ctrl_dyn.run() == 20

    # 相机断流 -> 12
    w_dead = _PatrolSimWorld(start_pose=(0.80, 0.82, 0.0), objects=[], camera_dead=True)
    ctrl_dead = pc.PatrolController(
        _PatrolSimNode(w_dead), site, {"bowl"}, occ_map=_ClearMap(), state_reader=w_dead.read_state, cfg=_fast_cfg(),
    )
    assert ctrl_dead.run() == 12
    assert ctrl_dead.last_result["reason"] == "front_camera_stale"


def test_scheme_b_departing_from_close_basket_edge_does_not_lock_in_place():
    """复现 00:18 实机场景：投篮离篮后位于距篮仅 0.52m 处且已掉头背对黄篮 (+110°) -> 必须顺畅驶往观察站并抓获西侧目标，绝不原地锁死或回退 20。"""
    site = load_patrol_site_config()
    # (1.85, 0.30) 距黄篮 (1.849, -0.216) 仅 0.516m (<= 0.62m)，车头朝西北 +110° 背对黄篮
    w = _PatrolSimWorld(
        start_pose=(1.85, 0.30, math.radians(110.0)),
        objects=[("banana", 0.35, 1.30)],
    )
    ctrl = pc.PatrolController(
        _PatrolSimNode(w), site, {"banana"}, occ_map=_ClearMap(), state_reader=w.read_state,
        last_found_xy=(2.35, 0.51),
        cfg=_fast_cfg(),
    )
    rc = ctrl.run()
    assert rc == 0, f"距篮 0.52m 背向脱困不应被护栏锁死: rc={rc}, res={ctrl.last_result}"
    assert ctrl.last_result["class_name"] == "banana"


def test_patrol_controller_dry_run_cli():
    p = subprocess.run(
        ["/usr/bin/python3", str(REPO_ROOT / "integration" / "patrol_controller.py")],
        capture_output=True, text=True, check=False,
    )
    assert p.returncode == 0, p.stderr
    assert "PATROL SCHEME-B DRY-RUN" in p.stdout
    assert "ST1_west(0.80,0.82,360°)" in p.stdout

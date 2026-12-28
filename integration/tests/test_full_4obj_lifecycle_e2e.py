"""连续 4 物体全生命周期端到端串联物理闭环仿真测试。

将 OpenTrashMissionController + PatrolController(方案B) + BasketReturnController(四阶段返篮)
串联在同一个连续 2D+RGB-D 物理世界中：每一阶段的真实结束位姿 (x, y, yaw) 原封不动传给下一阶段，
专门暴露并验证“上一段结束位置踩进下一段护栏死锁”的跨阶段衔接问题。
"""
from __future__ import annotations

import math
from pathlib import Path
import sys
import time
from types import SimpleNamespace

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT))
sys.path.insert(0, str(REPO_ROOT / "integration"))

import basket_return_controller as brc  # noqa: E402
import patrol_controller as pc  # noqa: E402
import rl_chassis_actions as rca  # noqa: E402
from basket_rgbd_detector import BasketObservation  # noqa: E402
from go2_look_move_object import ObjectMeasurement  # noqa: E402
from go2_piper_chassis_control import normalize_angle_rad  # noqa: E402
from integration.open_trash import open_trash_mission as otm  # noqa: E402
from integration.open_trash.spatial_trash_memory import SpatialTrashMemory, TrashMemoryEntry  # noqa: E402
from patrol_waypoint_runner import load_patrol_site_config  # noqa: E402


class _ClearMap:
    def clearance_at(self, _x: float, _y: float) -> float:
        return 0.80


class _DummyDash:
    def publish(self, _payload: dict) -> None:
        pass


class _ContinuousLabWorld:
    """跨巡检 -> 靠近 -> 抓取 -> 返篮 -> 投篮 -> 离篮 全流程共享的连续物理世界。"""

    def __init__(
        self,
        *,
        start_pose: tuple[float, float, float],
        ground_items: list[dict],  # [{"label": ..., "x": ..., "y": ...}]
        basket_xy: tuple[float, float] = (1.849, -0.216),
        short_backoff_cap_m: float = 0.14,  # 故意模拟倒车打滑/受限只退 14cm（紧贴篮边测试脱困！）
    ) -> None:
        self.rx, self.ry, self.ryaw = float(start_pose[0]), float(start_pose[1]), float(start_pose[2])
        self.bx, self.by = float(basket_xy[0]), float(basket_xy[1])
        self.ground_items = [dict(it) for it in ground_items]
        self.dropped_items: list[str] = []
        self.held_item: dict | None = None
        self.short_backoff_cap_m = float(short_backoff_cap_m)
        self.last_vx = 0.0
        self.last_wz = 0.0
        self.seq = 0
        self.collided_basket = False
        self.standing = True

    def _check_basket_collision(self) -> None:
        cam_x = self.rx + 0.179 * math.cos(self.ryaw)
        cam_y = self.ry + 0.179 * math.sin(self.ryaw)
        near_d = math.hypot(self.bx - cam_x, self.by - cam_y) - 0.20
        if near_d < 0.02:
            self.collided_basket = True

    def step(self, vx: float, wz: float, dt: float = 0.06) -> None:
        self.rx += float(vx) * math.cos(self.ryaw) * dt
        self.ry += float(vx) * math.sin(self.ryaw) * dt
        self.ryaw = normalize_angle_rad(self.ryaw + float(wz) * dt)
        self._check_basket_collision()

    def apply_stop_coast(self) -> None:
        if self.last_vx > 0.05:
            coast = 0.06 * min(1.0, self.last_vx / 0.22)
            self.rx += coast * math.cos(self.ryaw)
            self.ry += coast * math.sin(self.ryaw)
            self._check_basket_collision()
        elif abs(self.last_wz) > 0.05:
            sign = 1.0 if self.last_wz > 0.0 else -1.0
            self.ryaw = normalize_angle_rad(self.ryaw + sign * math.radians(3.0))
        self.last_vx = 0.0
        self.last_wz = 0.0

    def read_front_detector_state(self, _max_age_s: float = 2.5) -> dict:
        self.seq += 1
        targets = []
        c, s = math.cos(self.ryaw), math.sin(self.ryaw)
        for it in self.ground_items:
            dx, dy = it["x"] - self.rx, it["y"] - self.ry
            bx = dx * c + dy * s
            by = -dx * s + dy * c
            dist = math.hypot(bx, by)
            brg = math.degrees(math.atan2(-by, max(bx, 1e-6)))
            if bx > 0.35 and 0.38 <= dist <= 1.30 and abs(brg) <= 26.0:
                targets.append(
                    {
                        "class_name": it["label"],
                        "body_x": bx,
                        "body_y": by,
                        "bearing_deg": brg,
                        "confidence": 0.90,
                    }
                )
        return {"seq": self.seq, "wall_s": time.time(), "camera_ok": True, "targets": targets}

    def detect_basket_obs(self) -> BasketObservation | None:
        cam_x = self.rx + 0.179 * math.cos(self.ryaw)
        cam_y = self.ry + 0.179 * math.sin(self.ryaw)
        dx, dy = self.bx - cam_x, self.by - cam_y
        near_d = math.hypot(dx, dy) - 0.20
        brg_deg = -math.degrees(normalize_angle_rad(math.atan2(dy, dx) - self.ryaw))
        if near_d > 0.78 or near_d < 0.08 or abs(brg_deg) > 34.0:
            return None
        clipped = abs(brg_deg) > 24.0
        mask = np.zeros((480, 640), dtype=np.uint8)
        cx = int(np.clip(320 + brg_deg * 8.0, 100, 540))
        bbox = (480, 140, 639, 360) if (clipped and brg_deg > 0) else (
            (0, 140, 160, 360) if clipped else (max(10, cx - 90), 140, min(629, cx + 90), 360)
        )
        return BasketObservation(
            bbox_xyxy=bbox,
            center_pixel=((bbox[0] + bbox[2]) // 2, (bbox[1] + bbox[3]) // 2),
            mask_pixels=36000,
            area_fraction=0.18,
            depth_m=near_d + 0.03,
            near_depth_m=near_d,
            safety_depth_m=max(0.08, near_d - 0.015),
            depth_spread_m=0.06,
            depth_pixels=900,
            bearing_deg=brg_deg,
            position_camera_m=(0.0, 0.0, near_d),
            confidence=0.92,
            clipped=clipped,
            mask=mask,
        )


class _UnifiedSimNode:
    def __init__(self, world: _ContinuousLabWorld) -> None:
        self.world = world

    def is_ok(self) -> bool:
        return True

    def _check_rl_active_or_abort(self) -> bool:
        return self.world.standing

    def publish_vel(self, vx: float, _vy: float, wz: float) -> None:
        if abs(vx) < 1e-4 and abs(wz) < 1e-4:
            self.world.apply_stop_coast()
        else:
            self.world.last_vx = float(vx)
            self.world.last_wz = float(wz)

    def spin_once(self, timeout_sec: float = 0.03) -> None:
        if abs(self.world.last_vx) > 1e-4 or abs(self.world.last_wz) > 1e-4:
            self.world.step(self.world.last_vx, self.world.last_wz, dt=0.06)
        time.sleep(0.001)

    def stop_and_settle(self, timeout_s: float = 1.0, hold_s: float = 0.1) -> bool:
        self.world.apply_stop_coast()
        return True

    def lookup_xyyaw(self, _parent: str) -> tuple[float, float, float]:
        return (self.world.rx, self.world.ry, self.world.ryaw)

    def wait_xyyaw(self, parent: str, timeout_s: float = 3.0) -> tuple[float, float, float]:
        return self.lookup_xyyaw(parent)

    def front_lidar_min_m(self, max_age_s: float = 0.8) -> float | None:
        return 2.5

    def rear_lidar_min_m(self, max_age_s: float = 0.8) -> float | None:
        return 2.5

    def execute_turn_deg(self, delta_deg: float, *, timeout_s: float = 10.0) -> tuple[bool, str]:
        self.world.ryaw = normalize_angle_rad(self.world.ryaw + math.radians(float(delta_deg)))
        return True, f"rl_turn actual={delta_deg:+.1f}/{delta_deg:+.1f}deg"

    def execute_forward_m(self, distance_m: float, *, timeout_s: float = 12.0, abort_fn=None) -> tuple[bool, str]:
        prof = rca.RlServoProfile()
        moved = 0.0
        dt = 0.05
        early = ""
        for _ in range(400):
            if callable(abort_fn):
                why = abort_fn()
                if why:
                    early = why
                    break
            reached, vx, _wz = rca.compute_rl_forward_step(moved, float(distance_m), 0.0, prof)
            if reached:
                break
            self.world.last_vx = vx
            self.world.step(vx, 0.0, dt=dt)
            moved += vx * dt
            time.sleep(0.002)
        self.world.apply_stop_coast()
        actual = moved + (0.06 if moved > 0.0 else 0.0)
        suffix = f" [early_stop={early}]" if early else ""
        return True, f"rl_forward actual={actual:.3f}/{distance_m:.3f}m{suffix}"

    def execute_reverse_m(self, distance_m: float, *, timeout_s: float = 10.0, abort_fn=None) -> tuple[bool, str]:
        eff = min(float(distance_m), self.world.short_backoff_cap_m)
        self.world.step(-0.20, 0.0, dt=eff / 0.20)
        self.world.last_vx = 0.0
        return True, f"rl_reverse actual={eff:.3f}/{distance_m:.3f}m"


class _SimCam:
    def __init__(self) -> None:
        self._c = np.zeros((480, 640, 3), dtype=np.uint8)
        self._d = np.full((480, 640), 2.5, dtype=np.float32)
        self._i = SimpleNamespace(width=640, height=480, fx=607.0, fy=607.0, cx=320.0, cy=240.0)

    def start(self) -> None:
        pass

    def stop(self) -> None:
        pass

    def read(self):
        time.sleep(0.003)
        return SimpleNamespace(color_bgr=self._c, aligned_depth_m=self._d, intrinsics=self._i)


class _SimBasketDet:
    def __init__(self, world: _ContinuousLabWorld) -> None:
        self.world = world

    def detect(self, _c, _d, _i):
        return self.world.detect_basket_obs()


class _FullLifecycleSimAdapter:
    """将真实 PatrolController + BasketReturnController + compute_basket_radial_escape_point 全部串进主控状态机。"""

    def __init__(self, world: _ContinuousLabWorld, site_cfg, *, fail_first_approach: bool = False) -> None:
        self.world = world
        self.site_cfg = site_cfg
        self.node = _UnifiedSimNode(world)
        self.occ_map = _ClearMap()
        self.motion_backend = "rl"
        self._last_found_xy: tuple[float, float] | None = None
        self.fail_first_approach = fail_first_approach
        self.approach_calls = 0

    def get_robot_pose_xyyaw(self) -> tuple[float, float, float]:
        return (self.world.rx, self.world.ry, self.world.ryaw)

    def check_runtime_health(self) -> tuple[bool, str, str]:
        return True, "", "ok"

    def stand_up(self) -> None:
        self.world.standing = True

    def lie_down(self) -> None:
        self.world.standing = False

    def back_off_from_basket(self, distance_m: float) -> None:
        self.node.execute_reverse_m(distance_m)

    def depart_basket_for_next_cycle(self, distance_m: float) -> None:
        # 真实调用生产级径向脱困掉头函数（注意 world.short_backoff_cap_m=0.14m 模拟极限紧贴篮边！）
        self.back_off_from_basket(distance_m)
        fx, fy = pc.compute_basket_radial_escape_point(
            (self.world.rx, self.world.ry), self.site_cfg.basket_center_xy, escape_radius_m=1.15, min_y_m=0.65
        )
        err_deg = math.degrees(normalize_angle_rad(math.atan2(fy - self.world.ry, fx - self.world.rx) - self.world.ryaw))
        self.node.execute_turn_deg(err_deg)

    def run_patrol_sweep(self, memory: SpatialTrashMemory):
        excl = [
            (e.map_x, e.map_y)
            for e in memory.entries
            if e.status in ("COLLECTED", "SKIP_TEMP", "UNREACHABLE", "PICKED_IN_TRANSIT")
        ]
        ctrl = pc.PatrolController(
            self.node,
            self.site_cfg,
            {"yellow cube", "banana", "bowl", "zucchini"},
            occ_map=self.occ_map,
            state_reader=self.world.read_front_detector_state,
            excluded_xy=excl,
            last_found_xy=self._last_found_xy,
            cfg=pc.PatrolControllerConfig(
                verify_settle_s=0.005,
                verify_duration_s=0.05,
                verify_min_hits=2,
                camera_stale_limit_s=2.0,
                per_leg_timeout_s=15.0,
                per_spin_timeout_s=15.0,
                max_runtime_s=30.0,
            ),
        )
        rc = ctrl.run()
        if rc != 0:
            return False
        doc = ctrl.last_result
        mx, my = float(doc["map_xy"][0]), float(doc["map_xy"][1])
        self._last_found_xy = (mx, my)
        e = TrashMemoryEntry(
            id=memory._new_id(),
            label=str(doc["class_name"]),
            map_x=mx,
            map_y=my,
            status="CONFIRMED",
            static_obs_count=3,
            last_seen_ts=time.time(),
            static_samples_xy=[[mx, my]],
        )
        memory.entries.append(e)
        return e, (float(doc["body_x"]), float(doc["body_y"]), 0.05)

    def approach_locked_target(self, entry: TrashMemoryEntry, _anchor_body_xyz, _lock_file) -> bool:
        self.approach_calls += 1
        if self.fail_first_approach and self.approach_calls == 1:
            return False
        # 模拟视觉精靠近：对准物体并停在距物体 0.42m 处
        dx = entry.map_x - self.world.rx
        dy = entry.map_y - self.world.ry
        dist = math.hypot(dx, dy)
        yaw = math.atan2(dy, dx)
        self.world.ryaw = yaw
        move = max(0.0, dist - 0.42)
        self.world.rx += move * math.cos(yaw)
        self.world.ry += move * math.sin(yaw)
        return True

    def execute_grasp(self, entry: TrashMemoryEntry) -> otm.PickOutcome:
        # 从地面移除最靠近 entry 的真实物体，装入机械臂夹爪
        idx = min(
            range(len(self.world.ground_items)),
            key=lambda i: math.hypot(self.world.ground_items[i]["x"] - entry.map_x, self.world.ground_items[i]["y"] - entry.map_y),
        )
        self.world.held_item = self.world.ground_items.pop(idx)
        return otm.PickOutcome(success=True, grasp_mode_used="solid_antipodal", duration_s=1.0)

    def return_and_drop(self, _memory: SpatialTrashMemory) -> bool:
        cfg = brc.BasketReturnConfig(
            basket_center_xy=self.site_cfg.basket_center_xy,
            sample_warmup_s=0.01,
            max_runtime_s=25.0,
            servo_loss_timeout_s=0.18,
        )
        ret = brc.BasketReturnController(
            self.node,
            cfg,
            occ_map=self.occ_map,
            cam_source=_SimCam(),
            basket_detector=_SimBasketDet(self.world),
            dashboard_pub=_DummyDash(),
        )
        rc = ret.run(start_phase="auto")
        if rc != 0:
            return False
        self.world.standing = False
        assert self.world.held_item is not None
        self.world.dropped_items.append(self.world.held_item["label"])
        self.world.held_item = None
        return True


def test_continuous_4_object_full_lifecycle_e2e_no_stage_deadlock(tmp_path: Path):
    """端到端连续抓完 4 件极偏角落物体（含东北侧投篮后仅退 14cm 紧贴篮边），验证全程 4/4 通关、零撞篮、零卡死！"""
    site = load_patrol_site_config()
    world = _ContinuousLabWorld(
        start_pose=(1.66, 0.98, math.radians(-21.0)),
        ground_items=[
            {"label": "yellow cube", "x": 2.35, "y": 0.51},  # 第 1 件：中东，抓完从东北侧返篮投篮！
            {"label": "banana", "x": 0.40, "y": 1.40},       # 第 2 件：西北远角
            {"label": "bowl", "x": 0.30, "y": 0.10},         # 第 3 件：西南极角
            {"label": "zucchini", "x": 3.60, "y": 0.10},     # 第 4 件：东南极角
        ],
        short_backoff_cap_m=0.14,
    )
    mem = SpatialTrashMemory(persist_path=tmp_path / "mem4.json")
    ad = _FullLifecycleSimAdapter(world, site)
    ctrl = otm.OpenTrashMissionController(
        run_dir=tmp_path / "run4",
        memory=mem,
        occ_map=_ClearMap(),
        adapter=ad,
        target_count=4,
        direct_patrol_only=True,
    )
    ledger = ctrl.run()
    assert ledger["stop_reason"] == "TARGET_COUNT_REACHED", ledger
    assert ledger["collected_count"] == 4, ledger
    assert set(world.dropped_items) == {"yellow cube", "banana", "bowl", "zucchini"}
    assert not world.collided_basket
    assert len(world.ground_items) == 0


def test_northeast_side_drop_radial_escape_never_locks_at_cos_minus_015():
    """复现东北侧 (+35°) 投篮停在 (2.35, 0.15) 去 ST1_west 曾触发 cos=-0.153 锁死的边界：必须自动径向脱困顺利通过。"""
    site = load_patrol_site_config()
    ok, legs, _why = pc.plan_station_transit_legs((2.35, 0.15), (0.80, 0.82), _ClearMap(), site)
    assert ok is True and len(legs) >= 2
    # 第一段脱困点必须远离黄篮 (>= 0.88m) 且在安全北带 (y >= 0.44m)
    esc = legs[0]
    assert math.hypot(esc[0] - site.basket_center_xy[0], esc[1] - site.basket_center_xy[1]) >= 0.88
    assert esc[1] >= 0.44


def test_approach_failure_skips_immediately_and_blocked_reverse_accepts_or_aborts(tmp_path: Path):
    """验证 direct_patrol_only 靠近失败立刻标 SKIP_TEMP 去抓下一件；且防撞提前停绝不空转 8 轮。"""
    # 1) evaluate_approach_blocked_progress 防 8 轮空转
    m_close = ObjectMeasurement("banana", 0.46, 0.01, 2.0, 0.90, 0.46)
    dec1, s1, _ = rca.evaluate_approach_blocked_progress("REVERSE", 0.01, True, m_close, 0)
    assert dec1 == "ACCEPT_AS_DONE" and s1 == 0
    dec2, s2, _ = rca.evaluate_approach_blocked_progress("FORWARD", 0.01, True, m_close, 0)
    assert dec2 == "CONTINUE" and s2 == 1
    dec3, s3, _ = rca.evaluate_approach_blocked_progress("FORWARD", 0.01, True, m_close, s2)
    assert dec3 == "ABORT_BLOCKED" and s3 == 2

    # 2) 主控在 1 号物体靠近失败后立刻标 SKIP_TEMP 排除，直接转去抓住 2 号物体
    site = load_patrol_site_config()
    world = _ContinuousLabWorld(
        start_pose=(1.66, 0.98, math.radians(-21.0)),
        ground_items=[
            {"label": "yellow cube", "x": 2.35, "y": 0.51},
            {"label": "banana", "x": 0.40, "y": 1.40},
        ],
    )
    mem = SpatialTrashMemory(persist_path=tmp_path / "mem_skip.json")
    ad = _FullLifecycleSimAdapter(world, site, fail_first_approach=True)
    ctrl = otm.OpenTrashMissionController(
        run_dir=tmp_path / "run_skip",
        memory=mem,
        occ_map=_ClearMap(),
        adapter=ad,
        target_count=1,
        direct_patrol_only=True,
    )
    ledger = ctrl.run()
    assert ledger["collected_count"] == 1
    assert world.dropped_items == ["banana"]
    assert ad.approach_calls == 2

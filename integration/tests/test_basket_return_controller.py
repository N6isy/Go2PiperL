"""统一四阶段返篮控制器（BasketReturnController）全工况物理闭环仿真单元测试。

在真实 40.34° 相机上沿盲区截断、RL 6.5cm 刹停滑行、近距镂空跳深、
地面黄色干扰物、贴南侧死角与真实 lab_full_v1 地图下端到端验证。
"""
from __future__ import annotations

import math
from pathlib import Path
import subprocess
import sys
import time
from types import SimpleNamespace

import numpy as np
import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT))
sys.path.insert(0, str(REPO_ROOT / "integration"))

import basket_return_controller as brc  # noqa: E402
from basket_rgbd_detector import BasketObservation  # noqa: E402
from go2_look_move_dock import TargetMeasurement  # noqa: E402
from go2_piper_chassis_control import normalize_angle_rad  # noqa: E402


class _ClearMap:
    def clearance_at(self, _x: float, _y: float) -> float:
        return 0.70


class _WallBlockMap:
    """横在 y=0.90 的一道长墙，封死所有直通捕获弧路线。"""

    def clearance_at(self, _x: float, y: float) -> float:
        return 0.10 if 0.80 <= y <= 1.00 else 0.70


class _DummyDashboard:
    def __init__(self) -> None:
        self.events: list[dict] = []

    def publish(self, payload: dict) -> None:
        self.events.append(payload)


class _SimWorld:
    """高保真 2D + 40.34° 相机视场 + RL 惯性滑行 + 镂空跳深闭环物理仿真环境。"""

    def __init__(
        self,
        *,
        start_pose: tuple[float, float, float],
        basket_xy: tuple[float, float] = (1.849, -0.216),
        basket_radius_m: float = 0.20,
        camera_forward_m: float = 0.179,
        camera_max_visible_near_m: float = 0.78,  # 对应 40.34° 下俯相机上沿盲区：机身距篮心 > 1.16m 不可见
        camera_hfov_half_deg: float = 27.8,
        rl_coast_m: float = 0.065,
        yaw_map_bias_deg: float = 0.0,
        hollow_jump_below_m: float | None = None,
        dynamic_lidar_at_x: tuple[float, float] | None = None,
        decoy_yellow_near_map_dist: tuple[float, float, float] | None = None,
    ) -> None:
        self.rx, self.ry, self.ryaw = float(start_pose[0]), float(start_pose[1]), float(start_pose[2])
        self.bx, self.by = float(basket_xy[0]), float(basket_xy[1])
        self.basket_radius_m = float(basket_radius_m)
        self.camera_forward_m = float(camera_forward_m)
        self.camera_max_visible_near_m = float(camera_max_visible_near_m)
        self.camera_hfov_half_deg = float(camera_hfov_half_deg)
        self.rl_coast_m = float(rl_coast_m)
        self.yaw_map_bias_rad = math.radians(float(yaw_map_bias_deg))
        self.hollow_jump_below_m = hollow_jump_below_m
        self.dynamic_lidar_at_x = dynamic_lidar_at_x
        self.decoy_yellow_near_map_dist = decoy_yellow_near_map_dist
        self.last_vx = 0.0
        self.last_wz = 0.0
        self.min_basket_near_seen = 99.0
        self.collided_basket = False
        self.turn_count = 0
        self.forward_count = 0
        self.reverse_count = 0

    def true_camera_near_and_bearing(self) -> tuple[float, float]:
        cam_x = self.rx + self.camera_forward_m * math.cos(self.ryaw)
        cam_y = self.ry + self.camera_forward_m * math.sin(self.ryaw)
        dx = self.bx - cam_x
        dy = self.by - cam_y
        dist_center = math.hypot(dx, dy)
        near_d = dist_center - self.basket_radius_m
        # bearing > 0 表示目标在右侧（与 YellowBasketDetector 一致）
        ray_yaw = math.atan2(dy, dx)
        bearing_deg = -math.degrees(normalize_angle_rad(ray_yaw - self.ryaw))
        return near_d, bearing_deg

    def step_motion(self, vx: float, wz: float, dt: float = 0.05) -> None:
        self.rx += float(vx) * math.cos(self.ryaw) * dt
        self.ry += float(vx) * math.sin(self.ryaw) * dt
        self.ryaw = normalize_angle_rad(self.ryaw + float(wz) * dt)
        near_d, _ = self.true_camera_near_and_bearing()
        self.min_basket_near_seen = min(self.min_basket_near_seen, near_d)
        if near_d < 0.03:
            self.collided_basket = True

    def apply_stop_coast(self) -> None:
        if self.last_vx > 0.05:
            coast = self.rl_coast_m * min(1.0, self.last_vx / 0.22)
            self.rx += coast * math.cos(self.ryaw)
            self.ry += coast * math.sin(self.ryaw)
            near_d, _ = self.true_camera_near_and_bearing()
            self.min_basket_near_seen = min(self.min_basket_near_seen, near_d)
            if near_d < 0.03:
                self.collided_basket = True
        self.last_vx = 0.0
        self.last_wz = 0.0

    def map_pose(self) -> tuple[float, float, float]:
        # 模拟地图航向偏置（例如定位偶发偏 25°）
        return (self.rx, self.ry, normalize_angle_rad(self.ryaw + self.yaw_map_bias_rad))

    def odom_pose(self) -> tuple[float, float, float]:
        return (self.rx, self.ry, self.ryaw)

    def lidar_min_m(self) -> float | None:
        if self.dynamic_lidar_at_x is not None:
            min_x, max_x = self.dynamic_lidar_at_x
            if min_x <= self.rx <= max_x:
                return 0.34
        return 2.5

    def detect_basket_obs(self) -> BasketObservation | None:
        dist_map = math.hypot(self.bx - self.rx, self.by - self.ry)
        # 模拟场地远处的干扰 yellow_cube（距篮很远但相机看到一块黄色）
        if self.decoy_yellow_near_map_dist is not None:
            d_min, d_max, decoy_depth = self.decoy_yellow_near_map_dist
            if d_min <= dist_map <= d_max:
                return self._make_obs(decoy_depth, decoy_depth, 3.0, clipped=False)

        near_d, brg_deg = self.true_camera_near_and_bearing()
        if near_d > self.camera_max_visible_near_m or near_d < 0.08:
            return None
        if abs(brg_deg) > self.camera_hfov_half_deg + 8.0:
            return None

        # 模拟贴边碎片
        is_side_frag = abs(brg_deg) > (self.camera_hfov_half_deg - 4.0)
        meas_near = near_d
        meas_safe = max(0.08, near_d - 0.015)
        # 模拟近距镂空黄篮穿透跳测远壁（+0.26m）
        if self.hollow_jump_below_m is not None and near_d <= self.hollow_jump_below_m:
            meas_near = near_d + 0.26
            meas_safe = meas_near - 0.02

        return self._make_obs(meas_near, meas_safe, brg_deg, clipped=is_side_frag)

    @staticmethod
    def _make_obs(near_d: float, safe_d: float, brg_deg: float, *, clipped: bool) -> BasketObservation:
        mask = np.zeros((480, 640), dtype=np.uint8)
        if clipped:
            bbox = (480, 140, 639, 360) if brg_deg > 0 else (0, 140, 160, 360)
        else:
            cx = int(np.clip(320 + brg_deg * 8.0, 100, 540))
            bbox = (max(10, cx - 90), 140, min(629, cx + 90), 360)
        return BasketObservation(
            bbox_xyxy=bbox,
            center_pixel=((bbox[0] + bbox[2]) // 2, (bbox[1] + bbox[3]) // 2),
            mask_pixels=36000,
            area_fraction=0.18,
            depth_m=near_d + 0.03,
            near_depth_m=near_d,
            safety_depth_m=safe_d,
            depth_spread_m=0.06,
            depth_pixels=900,
            bearing_deg=brg_deg,
            position_camera_m=(0.0, 0.0, near_d),
            confidence=0.92,
            clipped=clipped,
            mask=mask,
        )


class _SimNode:
    def __init__(self, world: _SimWorld) -> None:
        self.world = world

    def is_ok(self) -> bool:
        return True

    def _check_rl_active_or_abort(self) -> bool:
        return True

    def spin_once(self, timeout_sec: float = 0.02) -> None:
        if abs(self.world.last_vx) > 1e-4 or abs(self.world.last_wz) > 1e-4:
            self.world.step_motion(self.world.last_vx, self.world.last_wz, dt=0.05)
        time.sleep(0.005)

    def publish_vel(self, vx: float, _vy: float, wz: float) -> None:
        if abs(vx) < 1e-4 and abs(wz) < 1e-4 and abs(self.world.last_vx) > 0.05:
            self.world.apply_stop_coast()
        else:
            self.world.last_vx = float(vx)
            self.world.last_wz = float(wz)

    def stop_and_settle(self, timeout_s: float = 1.0, hold_s: float = 0.1) -> bool:
        self.world.apply_stop_coast()
        return True

    def lookup_xyyaw(self, parent: str) -> tuple[float, float, float]:
        return self.world.map_pose() if parent == "map" else self.world.odom_pose()

    def wait_xyyaw(self, parent: str, timeout_s: float = 3.0) -> tuple[float, float, float]:
        return self.lookup_xyyaw(parent)

    def front_lidar_min_m(self, max_age_s: float = 0.8) -> float | None:
        return self.world.lidar_min_m()

    def execute_turn_deg(self, delta_deg: float, *, timeout_s: float = 10.0) -> tuple[bool, str]:
        self.world.turn_count += 1
        self.world.ryaw = normalize_angle_rad(self.world.ryaw + math.radians(float(delta_deg)))
        return True, f"rl_turn actual={delta_deg:+.1f}/{delta_deg:+.1f}deg"

    def execute_forward_m(self, distance_m: float, *, timeout_s: float = 12.0, abort_fn=None) -> tuple[bool, str]:
        from rl_chassis_actions import RlServoProfile, compute_rl_forward_step

        self.world.forward_count += 1
        prof = RlServoProfile()
        moved = 0.0
        dt = 0.05
        early = ""
        for _ in range(400):
            if callable(abort_fn):
                why = abort_fn()
                if why:
                    early = why
                    break
            reached, vx, _wz = compute_rl_forward_step(moved, float(distance_m), 0.0, prof)
            if reached:
                break
            self.world.last_vx = vx
            self.world.step_motion(vx, 0.0, dt=dt)
            moved += vx * dt
            time.sleep(0.005)
        self.world.apply_stop_coast()
        actual_with_coast = moved + (self.world.rl_coast_m if moved > 0.0 else 0.0)
        suffix = f" [early_stop={early}]" if early else ""
        return True, f"rl_forward actual={actual_with_coast:.3f}/{distance_m:.3f}m{suffix}"

    def execute_reverse_m(self, distance_m: float, *, timeout_s: float = 10.0) -> tuple[bool, str]:
        self.world.reverse_count += 1
        self.world.step_motion(-0.20, 0.0, dt=float(distance_m) / 0.20)
        self.world.last_vx = 0.0
        return True, f"rl_reverse actual={distance_m:.3f}/{distance_m:.3f}m"


class _SimCam:
    def __init__(self) -> None:
        self._running = False
        self._color = np.zeros((480, 640, 3), dtype=np.uint8)
        self._depth = np.full((480, 640), 2.5, dtype=np.float32)
        self._intr = SimpleNamespace(width=640, height=480, fx=607.0, fy=607.0, cx=320.0, cy=240.0)

    def start(self) -> None:
        self._running = True

    def stop(self) -> None:
        self._running = False

    def read(self):
        time.sleep(0.004)
        return SimpleNamespace(color_bgr=self._color, aligned_depth_m=self._depth, intrinsics=self._intr)


class _SimDetector:
    def __init__(self, world: _SimWorld) -> None:
        self.world = world

    def detect(self, _color, _depth, _intr):
        return self.world.detect_basket_obs()


def _make_fast_cfg(**overrides) -> brc.BasketReturnConfig:
    base = dict(
        sample_warmup_s=0.015,
        max_runtime_s=25.0,
        servo_loss_timeout_s=0.18,
    )
    base.update(overrides)
    return brc.BasketReturnConfig(**base)


def _run_sim(world: _SimWorld, *, occ_map=None, start_phase: str = "auto", cfg=None):
    use_cfg = cfg or _make_fast_cfg()
    node = _SimNode(world)
    dash = _DummyDashboard()
    ctrl = brc.BasketReturnController(
        node,
        use_cfg,
        occ_map=_ClearMap() if occ_map is None else occ_map,
        cam_source=_SimCam(),
        basket_detector=_SimDetector(world),
        dashboard_pub=dash,
    )
    rc = ctrl.run(start_phase=start_phase)
    near_d, brg = world.true_camera_near_and_bearing()
    return rc, near_d, brg, ctrl, dash


def test_real_1623_blind_zone_start_converges_cleanly():
    """复现 16:23 实机卡死点 (1.95, 1.06, 距篮 1.28m)：不再在盲区死转 12 圈，应直通捕获弧并丝滑入筐。"""
    world = _SimWorld(start_pose=(1.95, 1.06, math.radians(15.0)))
    rc, near_d, brg, ctrl, dash = _run_sim(world)
    assert rc == 0
    assert not world.collided_basket
    assert 0.14 <= near_d <= 0.25, f"终态近沿距离异常: {near_d:.3f}m"
    assert abs(brg) <= 8.0, f"终态偏角异常: {brg:+.1f}°"
    assert "APPROACH_ARC" in ctrl.phase_history
    assert "STATIONARY_FINALIZE" in ctrl.phase_history
    assert len(dash.events) > 0


def test_far_northwest_corner_ignores_decoy_yellow_cube_and_docks():
    """从西北远角 (0.50, 1.55) 返篮，途中距篮 1.7~2.1m 遇到干扰 yellow_cube 绝不误切视觉伺服，最终精准停靠。"""
    world = _SimWorld(
        start_pose=(0.50, 1.55, math.radians(-10.0)),
        decoy_yellow_near_map_dist=(1.55, 2.25, 0.55),
    )
    rc, near_d, brg, _ctrl, _dash = _run_sim(world)
    assert rc == 0
    assert not world.collided_basket
    assert 0.14 <= near_d <= 0.25
    assert abs(brg) <= 8.0


def test_southwest_south_edge_clamps_to_open_arc_and_avoids_basket_core():
    """贴近南侧桌沿的西南角 (0.40, -0.05) 必须钳位至开阔西弧端 +155°，不擦南桌腿、不穿黄篮核心。"""
    cfg = _make_fast_cfg()
    plan = brc.select_capture_arc_plan((0.40, -0.05, 0.0), _ClearMap(), cfg)
    assert plan.mode == "APPROACH_ARC"
    assert 145.0 <= plan.arc_angle_deg <= 155.0
    assert plan.arc_xy[1] >= 0.08  # 远离南侧桌腿

    world = _SimWorld(start_pose=(0.40, -0.05, 0.0))
    rc, near_d, brg, _ctrl, _dash = _run_sim(world, cfg=cfg)
    assert rc == 0
    assert not world.collided_basket
    assert 0.14 <= near_d <= 0.25
    assert abs(brg) <= 8.0


def test_already_inside_golden_zone_skips_approach_arc():
    """已经在开阔黄金视觉圈内 (1.85, 0.52, 距篮 0.74m) 直接跳过阶段 1 进入视觉捕获与伺服。"""
    world = _SimWorld(start_pose=(1.85, 0.52, math.radians(170.0)))
    rc, near_d, brg, ctrl, _dash = _run_sim(world)
    assert rc == 0
    assert not world.collided_basket
    assert 0.14 <= near_d <= 0.25
    assert abs(brg) <= 8.0
    assert "ACQUIRE_VISUAL" in ctrl.phase_history


def test_acquire_after_nav2_blind_nudge_pulls_basket_into_fov():
    """Nav2 绕障后停在盲区外 (1.85, 1.02, 距篮 1.24m) 启动 acquire：主动盲区拉近视野并稳停，绝不死转。"""
    world = _SimWorld(start_pose=(1.85, 1.02, math.radians(-88.0)))
    rc, near_d, brg, ctrl, _dash = _run_sim(world, start_phase="acquire")
    assert rc == 0
    assert not world.collided_basket
    assert 0.14 <= near_d <= 0.25
    assert ctrl._nudge_attempts >= 1


def test_acquire_with_26deg_map_yaw_bias_finds_basket_via_bounded_scan():
    """地图航向偏置 26° 时（刚好偏出相机中央视野），有界窄扇扫 1~2 步锁定黄篮并入筐。"""
    world = _SimWorld(
        start_pose=(1.85, 0.58, math.radians(-90.0)),
        yaw_map_bias_deg=26.0,
    )
    rc, near_d, brg, _ctrl, _dash = _run_sim(world, start_phase="acquire")
    assert rc == 0
    assert not world.collided_basket
    assert 0.14 <= near_d <= 0.25
    assert abs(brg) <= 8.0
    assert world.turn_count <= 5


def test_hollow_basket_depth_jump_stops_safely_without_collision():
    """近距镂空黄篮 <=0.34m 穿透跳测远壁 (+0.26m) 时，防跳深护栏立即刹停并安全验收，绝不撞篮。"""
    world = _SimWorld(
        start_pose=(1.85, 0.65, math.radians(-90.0)),
        hollow_jump_below_m=0.34,
    )
    rc, near_d, _brg, _ctrl, _dash = _run_sim(world)
    assert rc == 0
    assert not world.collided_basket
    assert near_d >= 0.12


def test_too_close_initial_pose_reverses_gently_then_converges():
    """初始已贴过近 (near_depth=0.13m < 0.16m) 时，阶段 4 轻退至安全隙后再验收通过。"""
    world = _SimWorld(start_pose=(1.849, 0.295, math.radians(-90.0)))
    # 校验初始 near_d 确实 < 0.16m
    n0, _ = world.true_camera_near_and_bearing()
    assert 0.10 <= n0 < 0.16
    rc, near_d, _brg, _ctrl, _dash = _run_sim(world, start_phase="acquire")
    assert rc == 0
    assert not world.collided_basket
    assert world.reverse_count >= 1
    assert 0.16 <= near_d <= 0.26


def test_static_wall_and_dynamic_obstacle_both_return_code_20_for_nav2():
    """静态墙阻挡与途中动态近障都必须安全退出并返回 20 交由 Nav2 绕行。"""
    w_static = _SimWorld(start_pose=(1.85, 1.40, math.radians(-90.0)))
    rc1, _, _, _, _ = _run_sim(w_static, occ_map=_WallBlockMap())
    assert rc1 == 20

    w_dyn = _SimWorld(
        start_pose=(0.40, 1.30, 0.0),
        dynamic_lidar_at_x=(0.55, 0.80),
    )
    rc2, _, _, _, _ = _run_sim(w_dyn, occ_map=_ClearMap())
    assert rc2 == 20


def test_real_lab_full_v1_map_arc_planning_across_six_field_points():
    """在真实实验室栅格地图 lab_full_v1.yaml 上验证 6 个实机典型起点均可合法规划捕获弧。"""
    from integration.open_trash.spatial_trash_memory import DEFAULT_MAP_YAML, OccupancyMapClearance

    if not DEFAULT_MAP_YAML.is_file():
        pytest.skip("lab_full_v1.yaml not present")
    occ = OccupancyMapClearance(DEFAULT_MAP_YAML)
    cfg = brc.load_return_config_from_yaml(REPO_ROOT / "integration" / "config" / "real_mission.local.yaml")

    field_points = [
        ("16:23香蕉点", (1.95, 1.06, 0.2)),
        ("西北角", (0.55, 1.35, -0.5)),
        ("东北角", (3.25, 1.25, 2.5)),
        ("西南边", (0.45, 0.10, 0.0)),
        ("东南边", (3.15, 0.20, 3.0)),
        ("近篮北侧", (1.85, 0.55, -1.5)),
    ]
    for name, pose in field_points:
        plan = brc.select_capture_arc_plan(pose, occ, cfg)
        assert plan.mode in ("APPROACH_ARC", "DIRECT_ACQUIRE"), f"{name} 规划异常: {plan}"
        assert 25.0 <= plan.arc_angle_deg <= 155.0, f"{name} 越过开阔扇区: {plan}"


def test_finalize_action_covers_creep_and_converge_guard():
    """验证近壁掉深中近距护栏 (CREEP_AND_CONVERGE) 精确映射为 CREEP_AND_DONE，不再漏接。"""
    cfg = brc.BasketReturnConfig()
    m = TargetMeasurement(
        near_depth_m=0.45,
        safety_depth_m=0.43,
        bearing_deg=-3.0,
        confidence=0.90,
        is_fragment=False,
        fills_lateral=False,
        bbox_xyxy=(200, 140, 440, 360),
    )
    act = brc.plan_stationary_finalize_action(m, cfg, prev_near_m=0.44, prev_fwd_m=0.12)
    assert act.kind == "CREEP_AND_DONE" and 0.05 <= act.value <= 0.08


def test_cli_dry_run_and_shell_syntax():
    for phase in ("auto", "acquire"):
        p = subprocess.run(
            ["/usr/bin/python3", str(REPO_ROOT / "integration" / "basket_return_controller.py"), "--start-phase", phase],
            capture_output=True,
            text=True,
            check=False,
        )
        assert p.returncode == 0, p.stderr
        assert f"phase={phase}" in p.stdout

    sh = subprocess.run(
        ["bash", "-n", str(REPO_ROOT / "integration" / "run_commissioning_return_only.sh")],
        capture_output=True,
        text=True,
        check=False,
    )
    assert sh.returncode == 0, sh.stderr

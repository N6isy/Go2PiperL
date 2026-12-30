from __future__ import annotations

import math
from pathlib import Path
import subprocess
import sys

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT))
sys.path.insert(0, str(REPO_ROOT / "integration"))

import rl_chassis_actions as rca  # noqa: E402
from integration.open_trash.open_trash_mission import LiveGo2RobotAdapter  # noqa: E402


def test_rl_forward_reverse_turn_servo_profiles():
    prof = rca.RlServoProfile()

    # Forward: stops at target - lead (0.30 - 0.055 = 0.245)
    reached, vx, wz = rca.compute_rl_forward_step(0.10, 0.30, 0.05, prof)
    assert not reached and vx == prof.forward_speed_mps and wz < 0.0
    reached2, vx2, _ = rca.compute_rl_forward_step(0.246, 0.30, 0.0, prof)
    assert reached2 and vx2 == 0.0

    # Very short forward hop still moves slightly rather than instant zero
    reached_s, vx_s, _ = rca.compute_rl_forward_step(0.0, 0.05, 0.0, prof)
    assert not reached_s and vx_s >= 0.20

    # Reverse: stops at target - lead (0.25 - 0.025 = 0.225)
    r_rev, vx_rev, _ = rca.compute_rl_reverse_step(0.10, 0.25, 0.0, prof)
    assert not r_rev and vx_rev == -prof.reverse_speed_mps
    r_rev2, vx_rev2, _ = rca.compute_rl_reverse_step(0.226, 0.25, 0.0, prof)
    assert r_rev2 and vx_rev2 == 0.0

    # Turn: left (+), right (-), and stop within lead_deg (3.0 deg)
    r_t1, wz_t1 = rca.compute_rl_turn_step(math.radians(25.0), prof)
    assert not r_t1 and wz_t1 == prof.turn_speed_rps
    r_t2, wz_t2 = rca.compute_rl_turn_step(math.radians(-8.0), prof)
    assert not r_t2 and wz_t2 == -prof.turn_small_speed_rps
    r_t3, wz_t3 = rca.compute_rl_turn_step(math.radians(2.5), prof)
    assert r_t3 and wz_t3 == 0.0


def test_extract_object_measurements_handles_targets_and_open_detections():
    st_targets = {
        "camera_ok": True,
        "targets": [
            {"class_name": "open_target", "body_x_m": 0.72, "body_y_m": -0.04, "bearing_deg": -3.1, "confidence": 0.85, "depth_m": 0.73}
        ],
    }
    res1 = rca.extract_object_measurements(st_targets, {"open_target"})
    assert len(res1) == 1 and abs(res1[0].body_x_m - 0.72) < 1e-6

    st_open = {
        "camera_ok": True,
        "targets": [],
        "open_detections": [
            {"label": "plastic bottle", "body_xyz": [0.95, 0.10, 0.05], "confidence": 0.77}
        ],
    }
    res2 = rca.extract_object_measurements(st_open, {"plastic bottle"})
    # 右手系 body_y=+0.10（目标在左侧）对应 bearing_deg < 0（左转 +yaw）
    assert len(res2) == 1 and res2[0].class_name == "plastic bottle" and res2[0].bearing_deg < 0.0
    assert rca.extract_object_measurements(st_open, {"paper cup"}) == []


def test_rl_chassis_dry_run_cli_and_shell_syntax():
    for mode in ("back-off", "scan360", "approach", "face-basket", "dock-basket", "direct-return-basket"):
        p = subprocess.run(
            ["/usr/bin/python3", str(REPO_ROOT / "integration" / "rl_chassis_actions.py"), "--mode", mode],
            capture_output=True, text=True, check=False,
        )
        assert p.returncode == 0, p.stderr
        assert f"mode={mode}" in p.stdout

    sh = subprocess.run(
        ["bash", "-n", str(REPO_ROOT / "integration" / "run_commissioning_return_only.sh")],
        capture_output=True, text=True, check=False,
    )
    assert sh.returncode == 0, sh.stderr


def test_open_trash_adapter_rl_backend_dry_run_and_preserved_hashes(tmp_path: Path):
    adapter = LiveGo2RobotAdapter(
        run_dir=tmp_path,
        detector_state_file=tmp_path / "state.json",
        go2_setup=Path("/tmp/unused.sh"),
        mission_yaml=REPO_ROOT / "integration" / "config" / "real_mission.local.yaml",
        dev_yoloe_wrist_url="http://127.0.0.1:18875/infer_wrist",
        prompts_list=["plastic bottle"],
        motion_backend="rl",
        execute=False,
    )
    assert adapter.motion_backend == "rl"
    assert adapter._ros_clean_env().get("GO2_MOTION_BACKEND") == "rl"
    adapter.stand_up()
    adapter.back_off_from_basket(0.25)
    adapter.lie_down()

    # Verify PiPER stationary scene / preserved hashes remain 100% untouched
    sys.path.insert(0, str(REPO_ROOT / "manipulation" / "piper_l"))
    import json
    from piper_l_task.stationary_installation import require_stationary_scene

    piper_root = REPO_ROOT / "manipulation" / "piper_l"
    cfg = json.loads((piper_root / "config" / "go2_runtime.json").read_text(encoding="utf-8"))
    cfg["_root"] = str(piper_root)
    require_stationary_scene(cfg)


def test_contract_with_real_front_yoloe_legacy_targets_and_basket_observation(tmp_path: Path):
    import numpy as np
    from basket_rgbd_detector import BasketObservation
    # 1) Verify front_yoloe_detector._to_legacy_target schema without importing torch into ROS2 system python
    det_src = (REPO_ROOT / "integration" / "open_trash" / "front_yoloe_detector.py").read_text(encoding="utf-8")
    for key in ('"class_name":', '"body_x":', '"body_y":', '"bearing_deg":', '"depth_m":'):
        assert key in det_src
    compat_targets = [{
        "class_name": "open_target",
        "confidence": 0.88,
        "body_x": 0.72,
        "body_y": -0.03,
        "body_z": 0.05,
        "bearing_deg": -2.4,
        "depth_m": 0.73,
        "mask_pixels": 320,
        "bbox_xyxy": [280, 210, 350, 310],
        "source_label": "plastic bottle",
        "track_id": "t1",
    }]
    open_dets = [{
        "label": "plastic bottle",
        "confidence": 0.88,
        "body_x": 0.72,
        "body_y": -0.03,
        "body_z": 0.05,
        "bearing_deg": -2.4,
        "depth_m": 0.73,
        "mask_pixels": 320,
        "bbox_xyxy": [280, 210, 350, 310],
        "track_id": "t1",
    }]
    state_payload = {"camera_ok": True, "targets": compat_targets, "open_detections": open_dets}
    meas_list = rca.extract_object_measurements(state_payload, {"open_target"})
    assert len(meas_list) == 1
    assert meas_list[0].class_name == "open_target"
    assert abs(meas_list[0].body_x_m - 0.72) < 1e-4
    assert abs(meas_list[0].body_y_m - (-0.03)) < 1e-4

    # 2) Real BasketObservation -> TargetMeasurement (including fills_lateral & fragment)
    mask = np.zeros((480, 640), dtype=np.uint8)
    obs_full = BasketObservation(
        bbox_xyxy=(0, 120, 639, 460), center_pixel=(320, 290), mask_pixels=50000,
        area_fraction=0.35, depth_m=0.32, near_depth_m=0.29, safety_depth_m=0.28,
        depth_spread_m=0.05, depth_pixels=1200, bearing_deg=1.2,
        position_camera_m=(0.01, 0.02, 0.29), confidence=0.92, clipped=True, mask=mask,
    )
    tm_full = rca.basket_observation_to_measurement(obs_full)
    assert tm_full.fills_lateral is True and tm_full.is_fragment is False

    obs_frag = BasketObservation(
        bbox_xyxy=(0, 120, 180, 460), center_pixel=(90, 290), mask_pixels=12000,
        area_fraction=0.10, depth_m=0.60, near_depth_m=0.58, safety_depth_m=0.55,
        depth_spread_m=0.05, depth_pixels=600, bearing_deg=24.0,
        position_camera_m=(-0.2, 0.02, 0.58), confidence=0.85, clipped=True, mask=mask,
    )
    tm_frag = rca.basket_observation_to_measurement(obs_frag)
    assert tm_frag.fills_lateral is False and tm_frag.is_fragment is True

    # 3) _build_nav2_launch_cmd() works cleanly for both sport and rl without TypeError
    for backend, expect_flag in (("sport", "speed:=0.14"), ("rl", "enable_motion_bridge:=false")):
        ad = LiveGo2RobotAdapter(
            run_dir=tmp_path,
            detector_state_file=tmp_path / "state.json",
            go2_setup=Path("/tmp/setup.sh"),
            mission_yaml=REPO_ROOT / "integration" / "config" / "real_mission.local.yaml",
            dev_yoloe_wrist_url="http://127.0.0.1:18875/infer_wrist",
            prompts_list=["plastic bottle"],
            motion_backend=backend,
            execute=False,
        )
        cmd = ad._build_nav2_launch_cmd()
        assert expect_flag in cmd and "return_to_drop_navigation.launch.py" in cmd

    # 4) run_commissioning_return_only.sh cleanup sources GO2_SETUP before rl stop
    sh_text = (REPO_ROOT / "integration" / "run_commissioning_return_only.sh").read_text(encoding="utf-8")
    assert "GO2_SETUP" in sh_text and "rl_locomotion_bridge.py" in sh_text
    assert 'rl_locomotion_bridge.py" --cli stop' in sh_text


def test_dock_near_drop_guard_tiers():
    # 1) 已抵近 (0.36 - 0.14 = 0.22 <= 0.25) 且跳测到 0.45m、正对 -> 立即停靠不盲推
    kind, step = rca.evaluate_dock_near_drop_guard(0.36, 0.14, 0.45, 3.0)
    assert kind == "STOP_CONVERGED" and step == 0.0
    # 2) 中近距 (0.44 - 0.12 = 0.32 in (0.25, 0.34]) 且跳测远壁、正对 -> 限幅微补 0.08m 后停靠
    kind2, step2 = rca.evaluate_dock_near_drop_guard(0.44, 0.12, 0.45, -4.0)
    assert kind2 == "CREEP_AND_CONVERGE" and 0.05 <= step2 <= 0.08
    # 3) 偏角过大 (>15deg) -> 严禁误判收敛，交给常规规划器纠偏
    kind3, _ = rca.evaluate_dock_near_drop_guard(0.36, 0.14, 0.45, 22.0)
    assert kind3 == "PASS"
    # 4) 正常距离衰减未跳变 -> PASS
    kind4, _ = rca.evaluate_dock_near_drop_guard(0.36, 0.14, 0.23, 2.0)
    assert kind4 == "PASS"


def test_direct_return_basket_straight_line_planner():
    class _ClearMap:
        def clearance_at(self, _x: float, _y: float) -> float:
            return 0.65

    class _BlockedMidMap:
        def clearance_at(self, x: float, y: float) -> float:
            return 0.12 if abs(x - 1.85) < 0.25 and abs(y - 0.80) < 0.25 else 0.70

    basket = (1.849, -0.216)
    # 1) 开阔直线：一步转向 + 直行
    p1 = rca.plan_direct_basket_approach((1.85, 1.35, 0.0), basket, _ClearMap())
    assert p1["feasible"] is True and p1["mode"] == "TURN_AND_DRIVE"
    assert abs(p1["turn_deg"] - (-90.0)) < 2.0
    assert 0.65 <= p1["drive_m"] <= 0.78

    # 2) 已在近区 (<=1.05m)：跳过直行直接转正进视觉精停
    p2 = rca.plan_direct_basket_approach((1.85, 0.55, 0.0), basket, _ClearMap())
    assert p2["feasible"] is True and p2["mode"] == "DIRECT_DOCK" and p2["drive_m"] == 0.0

    # 3) 中途有障碍：必须回退 Nav2
    p3 = rca.plan_direct_basket_approach((1.85, 1.35, 0.0), basket, _BlockedMidMap())
    assert p3["feasible"] is False and p3["mode"] == "FALLBACK_NAV2"


def test_approach_lock_anchor_sync_after_turn_and_forward(tmp_path):
    """复现实机 T01=(1.11,-0.46) 右转 -25° 对正后，锚点应同步旋转至正前方 (~1.20,+0.05) 不再跟丢。"""
    import json

    lock_file = tmp_path / "approach_lock.json"
    lock_file.write_text(
        json.dumps({"active": True, "target_label": "crumpled paper ball", "anchor_body_xyz": [1.11, -0.46, 0.04]}),
        encoding="utf-8",
    )
    nx, ny = rca.sync_approach_lock_file(lock_file, delta_yaw_deg=-25.0)
    assert abs(nx - 1.20) < 0.03 and abs(ny - 0.05) < 0.04
    saved = json.loads(lock_file.read_text(encoding="utf-8"))
    assert abs(saved["anchor_body_xyz"][0] - nx) < 1e-3

    nx2, ny2 = rca.sync_approach_lock_file(lock_file, delta_forward_m=0.40)
    assert abs(nx2 - (nx - 0.40)) < 1e-3 and abs(ny2 - ny) < 1e-3


def test_direct_return_rgbd_and_roi_guard_prevents_basket_collision():
    """验证即使地图定位漂移 (dist_map=1.6m)，只要前视识别到黄篮近沿或中下近障深度，立即刹车交视觉精停防撞篮。"""
    import numpy as np

    depth = np.full((120, 160), 2.0, dtype=np.float32)
    depth[60:105, 50:110] = 0.44
    roi_d = rca.compute_front_roi_min_depth_m(depth)
    assert roi_d is not None and abs(roi_d - 0.44) < 0.02

    # 场景 1：前视看到黄篮 0.72m，无视 map 漂移立刻交视觉精停
    act1, _ = rca.should_abort_direct_return_drive(
        dist_basket_map_m=1.60, lidar_min_m=1.80, basket_near_depth_m=0.72, front_roi_depth_m=0.90
    )
    assert act1 == "DOCK_HANDOFF"

    # 场景 2：未识别出黄篮但篮前 ROI 深度 <=0.48m，立即急停转视觉精停
    act2, _ = rca.should_abort_direct_return_drive(
        dist_basket_map_m=1.20, lidar_min_m=1.50, basket_near_depth_m=None, front_roi_depth_m=0.44
    )
    assert act2 == "DOCK_HANDOFF"

    # 场景 3：离篮很远遇到低矮障碍 -> 安全回退 Nav2 绕障
    act3, _ = rca.should_abort_direct_return_drive(
        dist_basket_map_m=2.10, lidar_min_m=1.50, basket_near_depth_m=None, front_roi_depth_m=0.42
    )
    assert act3 == "FALLBACK_NAV2"


def test_front_roi_filters_flat_floor_and_keeps_raised_obstacle():
    """验证 40.34° 下俯相机照到的平地砖 (body_z≈0) 不再误报低矮障碍，而 20cm 高障碍物能精准触发。"""
    import math
    from types import SimpleNamespace
    import numpy as np
    from camera_mount import CameraMount

    h, w = 240, 320
    fy, cy = 300.0, 120.0
    intr = SimpleNamespace(fy=fy, cy=cy)
    mount = CameraMount(height_m=0.399, pitch_down_deg=40.34)
    pitch = math.radians(mount.pitch_down_deg)

    # 1) 构造纯平地砖深度图（每像素 body_z == 0）
    ys = np.arange(h, dtype=np.float32)[:, None]
    denom = math.sin(pitch) + ((ys - cy) / fy) * math.cos(pitch)
    floor_depth = np.where(denom > 0.05, mount.height_m / np.maximum(denom, 0.05), 3.0).astype(np.float32)
    floor_depth = np.repeat(floor_depth, w, axis=1)
    assert rca.compute_front_roi_min_depth_m(floor_depth, intrinsics=intr, camera_mount=mount) is None

    # 2) 在画面中央放置一个 0.44m 远、高 0.22m 的障碍物/黄篮壁 -> 必须精准触发
    obs_depth = floor_depth.copy()
    obs_depth[75:125, 110:210] = 0.44
    d_obs = rca.compute_front_roi_min_depth_m(obs_depth, intrinsics=intr, camera_mount=mount)
    assert d_obs is not None and abs(d_obs - 0.44) < 0.02


def test_near_basket_fragment_suppressed_and_continuous_servo_law():
    """验证近距贴边不再触发左右摇摆，且连续视觉伺服控制律按偏角平滑纠偏并在近距安全收口。"""
    from types import SimpleNamespace

    # 1) 近距 0.39m、偏角 -3.7° 即使贴边也不应被判为碎片引发 ±8° 摇摆
    obs = SimpleNamespace(
        bbox_xyxy=(0, 120, 420, 460),
        mask=None,
        clipped=True,
        near_depth_m=0.39,
        safety_depth_m=0.35,
        bearing_deg=-3.7,
        confidence=0.92,
        narrow_side_fragment=True,
    )
    m = rca.basket_observation_to_measurement(obs)
    assert m.is_fragment is False

    # 2) 连续视觉伺服：目标在右侧 (+10°)，0.75m 远 -> 平滑前进且向右微纠偏 (wz < 0)
    st1, vx1, wz1, _ = rca.compute_continuous_basket_servo_cmd(0.75, 0.72, +10.0)
    assert st1 == "MOVE" and 0.10 <= vx1 <= 0.24 and wz1 < -0.05

    # 3) 到达 0.34m（<= 0.30 + 0.055 惯性余量）、偏角 +3.0° -> 判 REACHED 停稳交静止帧复核
    st2, vx2, wz2, _ = rca.compute_continuous_basket_servo_cmd(0.34, 0.31, +3.0)
    assert st2 == "REACHED" and vx2 == 0.0 and wz2 == 0.0

    # 4) 安全深度 <= 0.20m -> 立即 SAFETY_STOP
    st3, vx3, wz3, _ = rca.compute_continuous_basket_servo_cmd(0.25, 0.19, +2.0)
    assert st3 == "SAFETY_STOP" and vx3 == 0.0 and wz3 == 0.0


def test_run_dock_basket_continuous_servo_e2e_without_global_rclpy() -> None:
    """回归真机 NameError('rclpy' is not defined) 并验证：连续巡航平滑到位 -> 停稳静止新帧复核 -> 精确终段收口。"""
    import argparse
    import time
    import types

    import numpy as np

    class _SimEnv:
        def __init__(self, *, jump_far_wall: bool = False) -> None:
            self.x = 0.0
            self.near_m = 0.72
            self.brg_deg = +9.0
            self.jump_far_wall = jump_far_wall
            self.vel_cmds: list[tuple[float, float, float]] = []
            self.forward_steps: list[float] = []
            self.settled_count = 0

    def _run_sim(jump_far_wall: bool) -> tuple[int, _SimEnv]:
        env = _SimEnv(jump_far_wall=jump_far_wall)

        class _FakeNode:
            def is_ok(self) -> bool:
                return True

            def spin_once(self, timeout_sec: float = 0.02) -> None:
                time.sleep(0.004)

            def _check_rl_active_or_abort(self) -> bool:
                return True

            def lookup_xyyaw(self, parent: str):
                return (env.x, 0.0, 0.0)

            def wait_xyyaw(self, parent: str, timeout_s: float = 5.0):
                return (env.x, 0.0, 0.0)

            def publish_vel(self, vx: float, vy: float, wz: float) -> None:
                env.vel_cmds.append((vx, vy, wz))
                if vx > 0.0:
                    step = vx * 0.09
                    env.x += step
                    env.near_m = max(0.28, env.near_m - step)
                if abs(wz) > 1e-4:
                    env.brg_deg += math.degrees(wz) * 0.35

            def stop_and_settle(self, timeout_s: float = 1.6, hold_s: float = 0.25) -> bool:
                env.settled_count += 1
                # 模拟 Go2 收到 cmd_vel=0 后的迈步刹停惯性 (~0.04m)
                if env.vel_cmds and env.vel_cmds[-1][0] == 0.0 and any(v[0] > 0 for v in env.vel_cmds[-3:]):
                    env.x += 0.035
                    env.near_m = max(0.28, env.near_m - 0.035)
                return True

            def execute_forward_m(self, distance_m: float, *, timeout_s: float = 15.0, abort_fn=None):
                env.forward_steps.append(float(distance_m))
                env.x += float(distance_m)
                env.near_m = max(0.18, env.near_m - float(distance_m))
                return True, f"rl_forward actual={distance_m:.3f}/{distance_m:.3f}m"

            def execute_turn_deg(self, delta_deg: float, *, timeout_s: float = 14.0):
                env.brg_deg -= float(delta_deg)
                return True, f"rl_turn actual={delta_deg:+.1f}/{delta_deg:+.1f}deg"

            def execute_reverse_m(self, distance_m: float, *, timeout_s: float = 15.0):
                return True, f"rl_reverse actual={distance_m:.3f}/{distance_m:.3f}m"

        class _FakeCam:
            def start(self) -> None:
                pass

            def stop(self) -> None:
                pass

            def read(self):
                time.sleep(0.005)
                return types.SimpleNamespace(
                    color_bgr=np.zeros((64, 64, 3), dtype=np.uint8),
                    aligned_depth_m=np.zeros((64, 64), dtype=np.float32),
                    intrinsics=None,
                )

        class _FakeDetector:
            def detect(self, color_bgr, aligned_depth_m, intrinsics):
                meas_d = env.near_m
                if env.jump_far_wall and env.near_m <= 0.44:
                    meas_d = 0.68  # 模拟镂空近壁掉深突跳测到远端后壁
                return types.SimpleNamespace(
                    bbox_xyxy=(10, 10, 54, 54),
                    confidence=0.92,
                    near_depth_m=meas_d,
                    safety_depth_m=max(0.21, meas_d - 0.02),
                    bearing_deg=env.brg_deg,
                    narrow_side_fragment=False,
                    clipped=False,
                    mask=np.ones((64, 64), dtype=bool),
                )

        class _FakeDash:
            def publish(self, payload) -> None:
                pass

        args = argparse.Namespace(
            config=rca.DEFAULT_MISSION_YAML,
            stop_depth=0.30,
            final_advance_m=0.10,
            stop_bearing=7.0,
            max_runtime=15.0,
            host="127.0.0.1",
            port=5606,
            timeout=1.0,
        )
        rc = rca._run_dock_basket(
            _FakeNode(),
            args,
            cam_source=_FakeCam(),
            basket_detector=_FakeDetector(),
            dashboard_pub=_FakeDash(),
            sample_warmup_s=0.01,
        )
        return rc, env

    # 场景 A：正常从 0.72m (+9°) 连续视觉伺服走到 ~0.34m 刹停 -> 滑行至 ~0.305m -> 静止复核命中 DONE -> 精确执行 1 次终段前推
    rc_ok, env_ok = _run_sim(jump_far_wall=False)
    assert rc_ok == 0
    assert any(vx > 0.10 for vx, _, _ in env_ok.vel_cmds), "应当实际进入连续视觉伺服发出平滑速度"
    assert len(env_ok.forward_steps) == 1, "连续伺服停稳后必须经静止帧复核执行唯一 1 次精确终段收口，不重复盲推"
    assert 0.08 <= env_ok.forward_steps[0] <= 0.14

    # 场景 B：连续伺服逼近 <=0.44m 时近壁镂空掉深突跳 0.68m -> 立即 SAFETY_STOP 刹停，绝不再追加终段前推
    rc_guard, env_guard = _run_sim(jump_far_wall=True)
    assert rc_guard == 0
    assert env_guard.forward_steps == [], "触发防跳深保护后必须立即停靠，不得再往前推"


def test_head_collision_backoff_retry_and_final_body_x_042(tmp_path) -> None:
    """验证统一 --final-body-x 0.420 及遇到 go2_official_head_lower 过近碰撞时的 0.10m 直退原地重抓闭环。"""
    from integration.open_trash import open_trash_mission as otm
    from integration.open_trash.spatial_trash_memory import SpatialTrashMemory, TrashMemoryEntry

    src = (REPO_ROOT / "integration" / "open_trash" / "open_trash_mission.py").read_text(encoding="utf-8")
    assert "--final-body-x 0.420" in src

    class _FakeAdapter:
        def __init__(self, outcomes: list[otm.PickOutcome]) -> None:
            self.outcomes = list(outcomes)
            self.events: list[str] = []
            self._gave_target = False

        def get_robot_pose_xyyaw(self):
            return (0.5, 0.5, 0.0)

        def run_patrol_sweep(self, memory):
            if self._gave_target:
                return False
            self._gave_target = True
            e = TrashMemoryEntry(
                id="T01",
                label="banana",
                map_x=1.2,
                map_y=0.5,
                status="CONFIRMED",
                static_obs_count=3,
            )
            memory.entries.append(e)
            return e, (0.70, 0.0, 0.05)

        def approach_locked_target(self, entry, anchor_body_xyz, lock_file):
            self.events.append("approach")
            return True

        def lie_down(self):
            self.events.append("lie_down")

        def stand_up(self):
            self.events.append("stand_up")

        def back_off_from_basket(self, dist_m: float):
            self.events.append(f"back_off({dist_m:.2f})")

        def execute_grasp(self, entry):
            self.events.append("grasp")
            return self.outcomes.pop(0)

        def return_and_drop(self, memory):
            self.events.append("return_and_drop")
            return True

    # 场景 1：首抓报 HEAD_COLLISION_TOO_CLOSE -> 起立直退 0.10m -> 趴下重抓成功 -> 返篮计件
    mem1 = SpatialTrashMemory(persist_path=tmp_path / "mem1.json")
    ad1 = _FakeAdapter([
        otm.PickOutcome(success=False, error_code="HEAD_COLLISION_TOO_CLOSE"),
        otm.PickOutcome(success=True, grasp_mode_used="solid_antipodal"),
    ])
    ctrl1 = otm.OpenTrashMissionController(
        run_dir=tmp_path / "run1",
        memory=mem1,
        occ_map=None,
        adapter=ad1,
        target_count=1,
    )
    ledger1 = ctrl1.run()
    assert ledger1["collected_count"] == 1
    assert ledger1["stop_reason"] == "TARGET_COUNT_REACHED"
    assert ad1.events == [
        "approach",
        "lie_down",
        "grasp",
        "stand_up",
        "back_off(0.10)",
        "lie_down",
        "grasp",
        "stand_up",
        "return_and_drop",
    ]

    # 场景 2：直退重抓仍遇 ARM_NOT_STOWED -> 严禁起立，直接安全停机
    mem2 = SpatialTrashMemory(persist_path=tmp_path / "mem2.json")
    ad2 = _FakeAdapter([
        otm.PickOutcome(success=False, error_code="HEAD_COLLISION_TOO_CLOSE"),
        otm.PickOutcome(success=False, error_code="ARM_NOT_STOWED"),
    ])
    ctrl2 = otm.OpenTrashMissionController(
        run_dir=tmp_path / "run2",
        memory=mem2,
        occ_map=None,
        adapter=ad2,
        target_count=1,
    )
    ledger2 = ctrl2.run()
    assert ledger2["collected_count"] == 0
    assert ledger2["stop_reason"] == "ARM_NOT_STOWED_SAFE_STOP"
    assert ad2.events[-1] == "grasp"


def test_direct_patrol_skips_memory_wandering_and_stops_on_gripper_preflight_error(tmp_path) -> None:
    """验证 direct_patrol_only 失败直接跳过绝不触发预观测点乱走；夹爪开度异常立即停机；粗观察兜底构造正确。"""
    from integration.open_trash import open_trash_mission as otm
    from integration.open_trash.spatial_trash_memory import SpatialTrashMemory, TrashMemoryEntry
    from grasp_6dof.run_grasp6dof_cycle import build_coarse_fallback_fine_plan

    # 1) 验证粗观察兜底计划将 q_obs 对齐到当前停稳的 q_pregrasp
    coarse = {
        "stage_tag": "COARSE",
        "waypoints": {
            "q_obs": [0.0, 1.0, -0.1, 0.0, -0.8, 0.0],
            "q_pregrasp": [0.0, 1.3, -0.7, 0.0, 0.5, 0.0],
            "q_grasp": [0.0, 1.5, -0.8, 0.0, 0.6, 0.0],
        },
        "segments": {"to_pregrasp": [[0.0] * 6], "insert_to_grasp": [[0.1] * 6]},
    }
    fb = build_coarse_fallback_fine_plan(coarse, reason="bowl closeup miss")
    assert fb["waypoints"]["q_obs"] == coarse["waypoints"]["q_pregrasp"]
    assert fb["segments"]["to_pregrasp"] == [coarse["waypoints"]["q_pregrasp"]]
    assert fb["segments"]["insert_to_grasp"] == coarse["segments"]["insert_to_grasp"]

    # 2) direct_patrol_only=True 时，T01 抓失败直接标 SKIP_TEMP 跳过，绝不调用 navigate_to_pre_observation
    class _DirectAdapter:
        def __init__(self, outcome: otm.PickOutcome) -> None:
            self.outcome = outcome
            self.nav_called = False
            self.patrol_calls = 0

        def get_robot_pose_xyyaw(self):
            return (0.8, 0.9, 0.0)

        def navigate_to_pre_observation(self, entry, pose):
            self.nav_called = True
            return False, None

        def run_patrol_sweep(self, memory):
            self.patrol_calls += 1
            if self.patrol_calls > 1:
                return False
            e = TrashMemoryEntry(id="T01", label="bowl", map_x=1.1, map_y=1.2, status="CONFIRMED", static_obs_count=3)
            memory.entries.append(e)
            return e, (0.75, 0.0, 0.05)

        def approach_locked_target(self, entry, anchor_body_xyz, lock_file):
            return True

        def lie_down(self):
            pass

        def stand_up(self):
            pass

        def back_off_from_basket(self, dist_m: float):
            pass

        def execute_grasp(self, entry):
            return self.outcome

        def return_and_drop(self, memory):
            return True

    mem_a = SpatialTrashMemory(persist_path=tmp_path / "m_a.json")
    ad_a = _DirectAdapter(otm.PickOutcome(success=False, error_code="ERROR"))
    ctrl_a = otm.OpenTrashMissionController(
        run_dir=tmp_path / "r_a", memory=mem_a, occ_map=None, adapter=ad_a, target_count=2, direct_patrol_only=True
    )
    ledger_a = ctrl_a.run()
    assert not ad_a.nav_called, "direct_patrol_only 下禁止调用 navigate_to_pre_observation 绕圈乱走"
    assert mem_a.get_entry("T01").status == "SKIP_TEMP"
    assert ledger_a["stop_reason"] == "AREA_CLEAN_EARLY_STOP"

    # 3) 遇 GRIPPER_OR_ARM_PREFLIGHT_ERROR（如 36.4mm 夹爪异常）立即停机，不再继续巡检
    mem_b = SpatialTrashMemory(persist_path=tmp_path / "m_b.json")
    ad_b = _DirectAdapter(otm.PickOutcome(success=False, error_code="GRIPPER_OR_ARM_PREFLIGHT_ERROR"))
    ctrl_b = otm.OpenTrashMissionController(
        run_dir=tmp_path / "r_b", memory=mem_b, occ_map=None, adapter=ad_b, target_count=2, direct_patrol_only=True
    )
    ledger_b = ctrl_b.run()
    assert ledger_b["stop_reason"] == "GRIPPER_PREFLIGHT_SAFE_STOP"
    assert ad_b.patrol_calls == 1


def test_nine_stability_guards_end_to_end(tmp_path) -> None:
    """全面回归验证 9 项系统稳定性加固（使能联锁、健康门禁、防空转、相机断流、前后防撞、脚本回收与 RL 热检）。"""
    import json
    import time
    from integration.open_trash import open_trash_mission as otm
    from integration.open_trash.spatial_trash_memory import SpatialTrashMemory
    from integration.patrol_waypoint_runner import PatrolSiteConfig
    from integration.piper_return_guard import check_rl_bridge_thermal_file, evaluate_piper_carry_state

    # 1) 空载起立也必须校验 6 轴 all_enabled
    ok_dis, msg_dis, _ = evaluate_piper_carry_state(
        {
            "can": {"connected": True},
            "robot": {
                "q_deg": [0.0, 61.0, -6.0, 0.0, -50.0, 0.0],
                "enabled": [True, False, True, True, True, True],
                "gripper_width_mm": 95.0,
            },
        },
        require_payload=False,
    )
    assert ok_dis is False and "未使能" in msg_dis

    # 2) RL 循环健康看门狗：低电量、低压、高温、ESTOP 必拦；健康必放行
    now = time.time()
    ok1, c1, _ = otm.evaluate_rl_runtime_health({"tel_fresh": True, "wall_ts": now, "fsm": 2, "max_temp": 38.0, "soc": 18.0, "power_v": 27.5}, now)
    assert not ok1 and c1 == "LOW_BATTERY_SAFE_STOP"
    ok2, c2, _ = otm.evaluate_rl_runtime_health({"tel_fresh": True, "wall_ts": now, "fsm": 2, "max_temp": 38.0, "soc": 50.0, "power_v": 26.2}, now)
    assert not ok2 and c2 == "LOW_BATTERY_SAFE_STOP"
    ok3, c3, _ = otm.evaluate_rl_runtime_health({"tel_fresh": True, "wall_ts": now, "fsm": 2, "max_temp": 63.0, "soc": 50.0, "power_v": 29.0}, now)
    assert not ok3 and c3 == "OVERHEAT_SAFE_STOP"
    ok4, c4, _ = otm.evaluate_rl_runtime_health({"tel_fresh": True, "wall_ts": now, "fsm": 4, "max_temp": 35.0, "soc": 50.0, "power_v": 29.0}, now)
    assert not ok4 and c4 == "RL_HEALTH_SAFE_STOP"
    ok5, _, _ = otm.evaluate_rl_runtime_health({"tel_fresh": True, "wall_ts": now, "fsm": 2, "max_temp": 35.0, "soc": 75.0, "power_v": 29.5}, now)
    assert ok5 is True

    # 3) 物体靠近阶段前/后向激光与黄篮防撞护栏
    site = PatrolSiteConfig()
    assert rca.should_abort_object_approach_motion("forward", None, site, front_lidar_m=0.30) != ""
    assert rca.should_abort_object_approach_motion("reverse", None, site, rear_lidar_m=0.30) != ""
    # 距黄篮 0.50m 且背向黄篮 (+90°) 倒车（会撞进黄篮）-> 必拦；同位置往前走脱困 -> 放行
    assert rca.should_abort_object_approach_motion("reverse", (1.849, 0.284, math.radians(90.0)), site) != ""
    assert rca.should_abort_object_approach_motion("forward", (1.849, 0.284, math.radians(90.0)), site) == ""

    # 4) direct_patrol_only 遇 run_patrol_sweep 返回 True 不得死循环重巡；返回 CAMERA_STALE 报 FRONT_CAMERA_STALE
    class _GuardAdapter:
        def __init__(self, patrol_ret, health_ret=(True, "", "ok")):
            self.patrol_ret = patrol_ret
            self.health_ret = health_ret
            self.patrol_calls = 0
            self.lied = False
            self.motion_backend = "rl"

        def get_robot_pose_xyyaw(self):
            return (1.0, 1.0, 0.0)

        def check_runtime_health(self):
            return self.health_ret

        def run_patrol_sweep(self, _mem):
            self.patrol_calls += 1
            return self.patrol_ret

        def lie_down(self):
            self.lied = True

    ad_loop = _GuardAdapter(patrol_ret=True)
    ctrl_loop = otm.OpenTrashMissionController(
        run_dir=tmp_path / "r_loop", memory=SpatialTrashMemory(persist_path=tmp_path / "m_loop.json"),
        occ_map=None, adapter=ad_loop, target_count=3, direct_patrol_only=True,
    )
    led_loop = ctrl_loop.run()
    assert ad_loop.patrol_calls == 1 and led_loop["stop_reason"] == "AREA_CLEAN_EARLY_STOP" and ad_loop.lied

    ad_cam = _GuardAdapter(patrol_ret="CAMERA_STALE")
    ctrl_cam = otm.OpenTrashMissionController(
        run_dir=tmp_path / "r_cam", memory=SpatialTrashMemory(persist_path=tmp_path / "m_cam.json"),
        occ_map=None, adapter=ad_cam, target_count=3, direct_patrol_only=True,
    )
    led_cam = ctrl_cam.run()
    assert led_cam["stop_reason"] == "FRONT_CAMERA_STALE" and ad_cam.lied

    ad_low = _GuardAdapter(patrol_ret=False, health_ret=(False, "LOW_BATTERY_SAFE_STOP", "soc=18%"))
    ctrl_low = otm.OpenTrashMissionController(
        run_dir=tmp_path / "r_low", memory=SpatialTrashMemory(persist_path=tmp_path / "m_low.json"),
        occ_map=None, adapter=ad_low, target_count=3, direct_patrol_only=True,
    )
    led_low = ctrl_low.run()
    assert led_low["stop_reason"] == "LOW_BATTERY_SAFE_STOP" and ad_low.patrol_calls == 0 and ad_low.lied

    # 5) RL 模式直读桥接热检文件
    st_f = tmp_path / "rl_state.json"
    st_f.write_text(json.dumps({"tel_fresh": True, "wall_ts": time.time(), "fsm": 2, "fsm_name": "RL_ACTIVE", "max_temp": 36.0, "soc": 80.0}), encoding="utf-8")
    rc_ok, _ = check_rl_bridge_thermal_file(st_f)
    assert rc_ok == 0
    st_f.write_text(json.dumps({"tel_fresh": True, "wall_ts": time.time(), "fsm": 2, "fsm_name": "RL_ACTIVE", "max_temp": 67.0, "soc": 80.0}), encoding="utf-8")
    rc_hot, _ = check_rl_bridge_thermal_file(st_f)
    assert rc_hot == 3

    # 6) run_open_trash_mission.sh 语法正确且不使用 exec 破坏 trap cleanup
    sh_path = REPO_ROOT / "integration" / "open_trash" / "run_open_trash_mission.sh"
    sh_txt = sh_path.read_text(encoding="utf-8")
    assert 'exec "$SYSTEM_PY"' not in sh_txt
    sh_chk = subprocess.run(["bash", "-n", str(sh_path)], capture_output=True, text=True, check=False)
    assert sh_chk.returncode == 0, sh_chk.stderr

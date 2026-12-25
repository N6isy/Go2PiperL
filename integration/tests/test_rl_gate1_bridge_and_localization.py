"""Offline unit tests for Go2 v19 RL Gate 1 bridge, localization, and observer gates."""

from __future__ import annotations

import math
from pathlib import Path
import struct
import sys
import threading
import time

import numpy as np
import pytest

INTEGRATION_DIR = Path(__file__).resolve().parents[1]
PIPER_TOOLS_DIR = INTEGRATION_DIR.parent / "manipulation" / "piper_l" / "tools"
if str(INTEGRATION_DIR) not in sys.path:
    sys.path.insert(0, str(INTEGRATION_DIR))
if str(PIPER_TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(PIPER_TOOLS_DIR))

import rl_locomotion_bridge as rl_bridge  # noqa: E402
import fresh_lidar_cloud as flc  # noqa: E402
import go2_runtime_observer as obs  # noqa: E402


def _make_tel(fsm: int = 0, seq: int = 1, soc: float = 80.0, power_v: float = 29.5) -> dict:
    raw = struct.pack(
        rl_bridge.TEL_FMT,
        rl_bridge.TEL_MAGIC,
        seq,
        fsm,
        1.23, 30.0, soc, power_v, 1.5, 2.2,
        0.5, -0.2, 0.3, 0.1, 0.0,
        0.0, 0.0, 0.0,
        *([0.0] * 12),
        *([0.0] * 12),
        10, 10, 10, 10,
    )
    return rl_bridge.unpack_tel(raw)


def test_udp_pack_unpack_sizes_and_fields():
    assert rl_bridge.CMD_SIZE == 36
    assert rl_bridge.TEL_SIZE == 172
    pkt = rl_bridge.pack_cmd(seq=42, mode_cmd=3, vx=0.2, vy=-0.1, wz=0.3, body_pitch=0.0, base_height=0.0)
    assert len(pkt) == rl_bridge.CMD_SIZE
    magic, seq, mc, vx, vy, wz, pitch, height, rsv = struct.unpack(rl_bridge.CMD_FMT, pkt)
    assert magic == b"GRLC"
    assert seq == 42 and mc == 3
    assert vx == pytest.approx(0.2) and vy == pytest.approx(-0.1) and wz == pytest.approx(0.3)
    assert pitch == 0.0 and height == 0.0 and rsv == 0.0

    tel = _make_tel(fsm=2, seq=7, soc=77.0, power_v=28.8)
    assert tel["seq"] == 7 and tel["fsm"] == 2 and tel["fsm_name"] == "RL_ACTIVE"
    assert tel["soc"] == pytest.approx(77.0) and tel["power_v"] == pytest.approx(28.8)
    assert tel["odom_x"] == pytest.approx(0.5) and tel["odom_y"] == pytest.approx(-0.2)


def test_cmd_vel_watchdog_clamp_and_fsm_gate():
    now = 10.0
    # Non-RL_ACTIVE forced to zero
    assert rl_bridge.compute_safe_cmd_vel(0.3, 0.1, 0.2, now, now, rl_bridge.FSM_PASSIVE, False) == (0.0, 0.0, 0.0)
    assert rl_bridge.compute_safe_cmd_vel(0.3, 0.1, 0.2, now, now, rl_bridge.FSM_FIX_STAND, False) == (0.0, 0.0, 0.0)
    # Posture transition busy forced to zero
    assert rl_bridge.compute_safe_cmd_vel(0.3, 0.1, 0.2, now, now, rl_bridge.FSM_RL_ACTIVE, True) == (0.0, 0.0, 0.0)
    # Watchdog timeout (>0.35s) forced to zero
    assert rl_bridge.compute_safe_cmd_vel(0.3, 0.1, 0.2, now - 0.36, now, rl_bridge.FSM_RL_ACTIVE, False) == (0.0, 0.0, 0.0)
    # Clamp within limits
    assert rl_bridge.compute_safe_cmd_vel(1.0, -1.0, 2.0, now - 0.1, now, rl_bridge.FSM_RL_ACTIVE, False) == (
        rl_bridge.VX_MAX, rl_bridge.VY_MIN, rl_bridge.WZ_MAX
    )
    assert rl_bridge.compute_safe_cmd_vel(-1.0, 1.0, -2.0, now - 0.1, now, rl_bridge.FSM_RL_ACTIVE, False) == (
        rl_bridge.VX_MIN, rl_bridge.VY_MAX, rl_bridge.WZ_MIN
    )


def test_stand_up_clears_mode_cmd_on_fix_stand_and_rejects_estop():
    core = rl_bridge.BridgeCore()
    now = time.monotonic()
    core.update_tel(_make_tel(fsm=rl_bridge.FSM_ESTOP), now)
    ok, msg = core.run_stand_up()
    assert not ok and "ESTOP" in msg

    core.update_tel(_make_tel(fsm=rl_bridge.FSM_PASSIVE), time.monotonic())
    seen_mode_cmds: list[int] = []

    def sim_robot():
        time.sleep(0.05)
        seen_mode_cmds.append(core.mode_cmd)
        # Transition to FIX_STAND -> bridge must clear mode_cmd=2 immediately
        core.update_tel(_make_tel(fsm=rl_bridge.FSM_FIX_STAND), time.monotonic())
        assert core.mode_cmd == 0
        time.sleep(0.08)
        seen_mode_cmds.append(core.mode_cmd)
        core.update_tel(_make_tel(fsm=rl_bridge.FSM_RL_ACTIVE), time.monotonic())
        assert core.mode_cmd == 0

    t = threading.Thread(target=sim_robot, daemon=True)
    t.start()
    ok, _ = core.run_stand_up(sleep_fn=lambda s: time.sleep(min(s, 0.02)))
    t.join(timeout=2.0)
    assert ok
    assert 2 in seen_mode_cmds and 3 in seen_mode_cmds
    assert core.mode_cmd == 0


def test_lie_down_requires_passive_and_hardware_prone():
    core = rl_bridge.BridgeCore()
    now = time.monotonic()
    core.update_tel(_make_tel(fsm=rl_bridge.FSM_RL_ACTIVE), now)
    core.set_cmd_vel(0.3, 0.0, 0.0, now)
    core.update_lowstate(5.8, 0.0, [-2.80, -2.81, -2.80, -2.80], [0.0] * 12, now)

    def sim_robot():
        time.sleep(0.05)
        core.update_tel(_make_tel(fsm=rl_bridge.FSM_SIT_DOWN), time.monotonic())
        assert core.mode_cmd == 0
        time.sleep(0.05)
        core.update_tel(_make_tel(fsm=rl_bridge.FSM_PASSIVE), time.monotonic())
        for _ in range(25):
            core.update_lowstate(5.8, 0.0, [-2.80, -2.81, -2.80, -2.80], [0.0] * 12, time.monotonic())
            time.sleep(0.02)

    t = threading.Thread(target=sim_robot, daemon=True)
    t.start()
    ok, msg = core.run_lie_down(sleep_fn=lambda s: time.sleep(min(s, 0.02)))
    t.join(timeout=2.0)
    assert ok, msg
    assert core.raw_vx == 0.0 and core.mode_cmd == 0


def test_transform_cloud_xyz_to_odom_accuracy_and_tail_bytes_preserved():
    from sensor_msgs.msg import PointCloud2

    pts = np.array([[1.0, 0.0, 0.5], [0.0, 2.0, -0.3]], dtype=np.float32)
    tail0 = bytes(range(10, 30))
    tail1 = bytes(range(100, 120))
    raw = pts[0].tobytes() + tail0 + pts[1].tobytes() + tail1

    cloud = PointCloud2()
    cloud.header.frame_id = "utlidar_lidar"
    cloud.height = 1
    cloud.width = 2
    cloud.is_bigendian = False
    cloud.point_step = 32
    cloud.row_step = 64
    cloud.is_dense = True
    cloud.data = raw

    # +90 deg yaw rotation + translation (1.0, 2.0, 0.5)
    qz = math.sin(math.pi / 4.0)
    qw = math.cos(math.pi / 4.0)
    out = flc.transform_cloud_xyz_to_odom(cloud, (1.0, 2.0, 0.5), (0.0, 0.0, qz, qw))
    assert out.header.frame_id == "odom"
    assert len(out.data) == 64
    out_bytes = bytes(out.data)
    p0 = np.frombuffer(out_bytes[0:12], dtype=np.float32)
    p1 = np.frombuffer(out_bytes[32:44], dtype=np.float32)
    assert np.allclose(p0, [1.0, 3.0, 1.0], atol=1e-5)
    assert np.allclose(p1, [-1.0, 2.0, 0.2], atol=1e-5)
    assert out_bytes[12:32] == tail0
    assert out_bytes[44:64] == tail1


def test_fresh_lidar_cloud_rl_freeze_logic():
    assert flc.should_freeze_slam_scan_rl(0, 1.0, 0.1) is True   # PASSIVE
    assert flc.should_freeze_slam_scan_rl(3, 1.0, 0.1) is True   # SIT_DOWN
    assert flc.should_freeze_slam_scan_rl(4, 1.0, 0.1) is True   # ESTOP
    assert flc.should_freeze_slam_scan_rl(2, 12.0, 0.1) is True  # large pitch
    assert flc.should_freeze_slam_scan_rl(2, -15.0, 0.1) is True
    assert flc.should_freeze_slam_scan_rl(2, 1.0, 1.6) is True   # stale status
    assert flc.should_freeze_slam_scan_rl(None, 1.0, 0.1) is True
    assert flc.should_freeze_slam_scan_rl(2, 1.5, 0.1) is False  # RL_ACTIVE normal
    assert flc.should_freeze_slam_scan_rl(1, 3.0, 0.1) is False  # FIX_STAND normal


def test_evaluate_rl_prone_stationary_all_5_gates_and_lease_ready():
    now_mono = 100.0
    now_wall = 1700000000.0
    good_bridge = {"wall_ts": now_wall - 0.1, "fsm": 0}
    good_low = {"rx_mono": now_mono - 0.1, "calf_q": [-2.8, -2.8, -2.8, -2.8], "leg_dq": [0.0] * 12}

    ok, sport = obs.evaluate_rl_prone_stationary(good_bridge, good_low, now_mono, now_wall, base_mode=7)
    assert ok is True
    assert sport == {"mode": 7, "error_code": 0, "velocity": [0.0, 0.0, 0.0], "yaw_speed": 0.0}
    record = {"sport": sport, "observed_mono": now_mono, "sport_fresh": True, "steady_s": 2.5}
    assert obs.lease_ready(record, now_mono, 7, min_steady_s=2.0) is True

    # 1. bridge_state stale
    assert obs.evaluate_rl_prone_stationary({"wall_ts": now_wall - 0.6, "fsm": 0}, good_low, now_mono, now_wall)[0] is False
    # 1b. fsm != PASSIVE
    assert obs.evaluate_rl_prone_stationary({"wall_ts": now_wall - 0.1, "fsm": 2}, good_low, now_mono, now_wall)[0] is False
    # 2. lowstate stale
    assert obs.evaluate_rl_prone_stationary(good_bridge, {**good_low, "rx_mono": now_mono - 0.6}, now_mono, now_wall)[0] is False
    # 3. calf angle not prone
    assert obs.evaluate_rl_prone_stationary(good_bridge, {**good_low, "calf_q": [-2.8, -1.6, -2.8, -2.8]}, now_mono, now_wall)[0] is False
    # 4. leg moving
    moving_dq = [0.0] * 12
    moving_dq[5] = 0.25
    assert obs.evaluate_rl_prone_stationary(good_bridge, {**good_low, "leg_dq": moving_dq}, now_mono, now_wall)[0] is False
    # 5. NaN reading
    nan_calf = [-2.8, float("nan"), -2.8, -2.8]
    assert obs.evaluate_rl_prone_stationary(good_bridge, {**good_low, "calf_q": nan_calf}, now_mono, now_wall)[0] is False


def test_factory_inverted_lidar_extrinsic_forward_and_yaw():
    import struct
    from sensor_msgs.msg import PointCloud2, PointField

    # Point at (-1.0, +0.5, +0.174) in inverted utlidar_lidar frame should map to forward (+X) and left (+Y) in base/odom
    cloud = PointCloud2()
    cloud.header.frame_id = "utlidar_lidar"
    cloud.height = 1
    cloud.width = 1
    cloud.point_step = 32
    cloud.row_step = 32
    cloud.is_bigendian = False
    cloud.is_dense = True
    cloud.fields = [
        PointField(name="x", offset=0, datatype=7, count=1),
        PointField(name="y", offset=4, datatype=7, count=1),
        PointField(name="z", offset=8, datatype=7, count=1),
    ]
    cloud.data = struct.pack("<fff4xfff4x", -1.0, 0.5, 0.174, 42.0, 1.0, 0.01)

    out0 = flc.transform_cloud_xyz_to_odom(
        cloud, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0),
        lidar_xyz=flc.RL_LIDAR_XYZ, lidar_rpy=flc.RL_LIDAR_RPY,
    )
    x0, y0, z0 = struct.unpack("<fff", bytes(out0.data)[:12])
    assert x0 > 1.25 and abs(y0 - 0.5) < 1e-4 and abs(z0 - 0.045) < 0.03

    # Rotate base +90 deg CCW around Z: forward (+X) point must rotate to +Y in odom (right-handed, no mirror flip)
    s45 = math.sin(math.pi / 4.0)
    out90 = flc.transform_cloud_xyz_to_odom(
        cloud, (0.0, 0.0, 0.0), (0.0, 0.0, s45, s45),
        lidar_xyz=flc.RL_LIDAR_XYZ, lidar_rpy=flc.RL_LIDAR_RPY,
    )
    x90, y90, z90 = struct.unpack("<fff", bytes(out90.data)[:12])
    assert abs(x90 - (-y0)) < 1e-4 and abs(y90 - x0) < 1e-4 and abs(z90 - z0) < 1e-4


def test_rl_bridge_stand_up_arm_interlock(monkeypatch):
    monkeypatch.delenv("GO2_RL_SKIP_ARM_CHECK", raising=False)
    stowed_mon = {
        "can": {"connected": True},
        "robot": {"q_deg": [0.0, 61.0, -6.0, 0.0, -50.0, 0.0], "gripper_width_mm": 95.0, "enabled": [True] * 6},
    }
    ok, _ = rl_bridge.check_piper_stowed_for_stand(fetch_fn=lambda: stowed_mon)
    assert ok is True

    extended_mon = {
        "can": {"connected": True},
        "robot": {"q_deg": [-6.5, 93.8, -86.9, 3.3, 66.4, -9.1], "gripper_width_mm": 95.0, "enabled": [True] * 6},
    }
    ok_ext, msg_ext = rl_bridge.check_piper_stowed_for_stand(fetch_fn=lambda: extended_mon)
    assert ok_ext is False and "安全联锁阻断起立" in msg_ext

    ok_off, _ = rl_bridge.check_piper_stowed_for_stand(fetch_fn=lambda: None)
    assert ok_off is False

#!/usr/bin/env python3
"""Go2 v19 RL locomotion ROS 2 <-> UDP bridge (exclusive owner of UDP 19001/19002).

Protocol matches go2_rl_ctrl.cpp / io_and_recorder.hpp byte-for-byte:
  CMD_FMT = "<4sIIffffff"
  TEL_FMT = "<4sII14f12f12f4h"
"""

from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import socket
import struct
import threading
import time
from typing import Any

CMD_FMT = "<4sIIffffff"
CMD_MAGIC = b"GRLC"
CMD_SIZE = struct.calcsize(CMD_FMT)

TEL_FMT = "<4sII14f12f12f4h"
TEL_MAGIC = b"GRLT"
TEL_SIZE = struct.calcsize(TEL_FMT)

FSM_PASSIVE = 0
FSM_FIX_STAND = 1
FSM_RL_ACTIVE = 2
FSM_SIT_DOWN = 3
FSM_ESTOP = 4

FSM_NAMES = {
    FSM_PASSIVE: "PASSIVE",
    FSM_FIX_STAND: "FIX_STAND",
    FSM_RL_ACTIVE: "RL_ACTIVE",
    FSM_SIT_DOWN: "SIT_DOWN",
    FSM_ESTOP: "ESTOP",
}

CALF_INDICES = (2, 5, 8, 11)
DEFAULT_STATE_PATH = Path("/tmp/go2_rl_bridge_state.json")
DEFAULT_BOARD_IP = os.environ.get("GO2_RL_BOARD_IP", "192.168.123.117")
DEFAULT_CMD_PORT = 19001
DEFAULT_TEL_PORT = 19002

CMD_WATCHDOG_S = 0.35
TEL_STALE_S = 0.50
LOWSTATE_STALE_S = 0.50
PRONE_CALF_MAX_RAD = -2.40
STATIONARY_MAX_DQ_RPS = 0.25
PRONE_HOLD_S = 0.30
RL_BLEND_WAIT_S = 0.60
LIE_DOWN_SETTLE_S = 0.45

VX_MIN, VX_MAX = -0.35, 0.45
VY_MIN, VY_MAX = -0.25, 0.25
WZ_MIN, WZ_MAX = -0.65, 0.65


def clamp(value: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, float(value)))


def pack_cmd(
    seq: int,
    mode_cmd: int = 0,
    vx: float = 0.0,
    vy: float = 0.0,
    wz: float = 0.0,
    body_pitch: float = 0.0,
    base_height: float = 0.0,
    reserved: float = 0.0,
) -> bytes:
    return struct.pack(
        CMD_FMT,
        CMD_MAGIC,
        int(seq) & 0xFFFFFFFF,
        int(mode_cmd) & 0xFFFFFFFF,
        float(vx),
        float(vy),
        float(wz),
        float(body_pitch),
        float(base_height),
        float(reserved),
    )


def unpack_tel(data: bytes) -> dict[str, Any]:
    if len(data) != TEL_SIZE:
        raise ValueError(f"unexpected telemetry size: {len(data)} != {TEL_SIZE}")
    fields = struct.unpack(TEL_FMT, data)
    magic = fields[0]
    if magic != TEL_MAGIC:
        raise ValueError(f"unexpected telemetry magic: {magic!r}")
    seq = int(fields[1])
    fsm = int(fields[2])
    floats14 = fields[3:17]
    q_leg = list(fields[17:29])
    dq_leg = list(fields[29:41])
    foot_force = list(fields[41:45])
    return {
        "seq": seq,
        "fsm": fsm,
        "fsm_name": FSM_NAMES.get(fsm, f"UNKNOWN({fsm})"),
        "mono_s": float(floats14[0]),
        "max_temp": float(floats14[1]),
        "soc": float(floats14[2]),
        "power_v": float(floats14[3]),
        "tilt_deg": float(floats14[4]),
        "dt_max_ms": float(floats14[5]),
        "odom_x": float(floats14[6]),
        "odom_y": float(floats14[7]),
        "odom_yaw": float(floats14[8]),
        "odom_vx": float(floats14[9]),
        "odom_vy": float(floats14[10]),
        "cmd_vx": float(floats14[11]),
        "cmd_vy": float(floats14[12]),
        "cmd_wz": float(floats14[13]),
        "q_leg": q_leg,
        "dq_leg": dq_leg,
        "foot_force": foot_force,
    }


def compute_safe_cmd_vel(
    raw_vx: float,
    raw_vy: float,
    raw_wz: float,
    last_cmd_mono: float,
    now_mono: float,
    fsm: int | None,
    posture_busy: bool,
) -> tuple[float, float, float]:
    """Clamp cmd_vel and force zero when stale, non-RL_ACTIVE, or during posture transition."""
    if posture_busy or fsm != FSM_RL_ACTIVE:
        return (0.0, 0.0, 0.0)
    if last_cmd_mono <= 0.0 or (now_mono - last_cmd_mono) > CMD_WATCHDOG_S:
        return (0.0, 0.0, 0.0)
    if not (math.isfinite(raw_vx) and math.isfinite(raw_vy) and math.isfinite(raw_wz)):
        return (0.0, 0.0, 0.0)
    return (
        clamp(raw_vx, VX_MIN, VX_MAX),
        clamp(raw_vy, VY_MIN, VY_MAX),
        clamp(raw_wz, WZ_MIN, WZ_MAX),
    )


def check_lowstate_prone_stationary(
    lowstate: dict[str, Any] | None,
    now_mono: float,
    *,
    max_calf_rad: float = PRONE_CALF_MAX_RAD,
    max_dq_rps: float = STATIONARY_MAX_DQ_RPS,
) -> tuple[bool, bool, bool]:
    """Return (lowstate_fresh, prone_verified, legs_stationary)."""
    if not lowstate:
        return (False, False, False)
    rx_mono = lowstate.get("rx_mono")
    if rx_mono is None or not (0.0 <= now_mono - float(rx_mono) <= LOWSTATE_STALE_S):
        return (False, False, False)
    q_calves = lowstate.get("calf_q", [])
    dq_legs = lowstate.get("leg_dq", [])
    if len(q_calves) != 4 or len(dq_legs) < 12:
        return (True, False, False)
    if not all(math.isfinite(float(x)) for x in list(q_calves) + list(dq_legs[:12])):
        return (True, False, False)
    prone = all(float(q) <= max_calf_rad for q in q_calves)
    stationary = max(abs(float(d)) for d in dq_legs[:12]) <= max_dq_rps
    return (True, prone, stationary)


class BridgeCore:
    """Thread-safe state machine and command arbitration core (unit-testable without rclpy)."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self.seq = 0
        self.tel: dict[str, Any] | None = None
        self.tel_rx_mono = 0.0
        self.lowstate: dict[str, Any] | None = None
        self.raw_vx = 0.0
        self.raw_vy = 0.0
        self.raw_wz = 0.0
        self.last_cmd_mono = 0.0
        self.mode_cmd = 0
        self.posture_busy = False
        self._prone_hold_since = 0.0

    def update_tel(self, tel: dict[str, Any], now_mono: float) -> None:
        with self._lock:
            self.tel = dict(tel)
            self.tel_rx_mono = float(now_mono)
            # Clear one-shot mode_cmd immediately when target transition is observed.
            fsm = int(tel["fsm"])
            if self.mode_cmd == 2 and fsm in (FSM_FIX_STAND, FSM_RL_ACTIVE):
                self.mode_cmd = 0
            elif self.mode_cmd == 3 and fsm == FSM_RL_ACTIVE:
                self.mode_cmd = 0
            elif self.mode_cmd == 4 and fsm in (FSM_SIT_DOWN, FSM_PASSIVE):
                self.mode_cmd = 0

    def update_lowstate(
        self,
        pitch_deg: float,
        yaw_rate_rps: float,
        calf_q: list[float],
        leg_dq: list[float],
        now_mono: float,
    ) -> None:
        with self._lock:
            self.lowstate = {
                "rx_mono": float(now_mono),
                "pitch_deg": float(pitch_deg),
                "yaw_rate_rps": float(yaw_rate_rps),
                "calf_q": [float(x) for x in calf_q[:4]],
                "leg_dq": [float(x) for x in leg_dq[:12]],
            }

    def set_cmd_vel(self, vx: float, vy: float, wz: float, now_mono: float) -> None:
        with self._lock:
            self.raw_vx = float(vx)
            self.raw_vy = float(vy)
            self.raw_wz = float(wz)
            self.last_cmd_mono = float(now_mono)

    def emergency_stop_vel(self) -> None:
        with self._lock:
            self.raw_vx = 0.0
            self.raw_vy = 0.0
            self.raw_wz = 0.0
            self.last_cmd_mono = 0.0

    def next_cmd_packet(self, now_mono: float) -> tuple[bytes, tuple[float, float, float], int]:
        with self._lock:
            self.seq = (self.seq + 1) & 0xFFFFFFFF
            fsm = int(self.tel["fsm"]) if self.tel and (now_mono - self.tel_rx_mono <= TEL_STALE_S) else None
            vx, vy, wz = compute_safe_cmd_vel(
                self.raw_vx, self.raw_vy, self.raw_wz,
                self.last_cmd_mono, now_mono, fsm, self.posture_busy,
            )
            mc = int(self.mode_cmd)
            pkt = pack_cmd(self.seq, mc, vx, vy, wz, 0.0, 0.0, 0.0)
            return pkt, (vx, vy, wz), mc

    def snapshot(self, now_mono: float, now_wall: float) -> dict[str, Any]:
        with self._lock:
            tel = dict(self.tel) if self.tel else {}
            tel_fresh = self.tel is not None and (0.0 <= now_mono - self.tel_rx_mono <= TEL_STALE_S)
            ls = dict(self.lowstate) if self.lowstate else None
            ls_fresh, prone, stationary = check_lowstate_prone_stationary(ls, now_mono)
            fsm = int(tel["fsm"]) if tel_fresh and "fsm" in tel else -1
            return {
                "wall_ts": float(now_wall),
                "mono_ts": float(now_mono),
                "tel_fresh": bool(tel_fresh),
                "fsm": fsm,
                "fsm_name": FSM_NAMES.get(fsm, "STALE" if not tel_fresh else f"UNKNOWN({fsm})"),
                "soc": float(tel.get("soc", 0.0)) if tel_fresh else None,
                "power_v": float(tel.get("power_v", 0.0)) if tel_fresh else None,
                "max_temp": float(tel.get("max_temp", 0.0)) if tel_fresh else None,
                "tilt_deg": float(tel.get("tilt_deg", 0.0)) if tel_fresh else None,
                "pitch_deg": float(ls["pitch_deg"]) if (ls and ls_fresh) else None,
                "yaw_rate_rps": float(ls["yaw_rate_rps"]) if (ls and ls_fresh) else None,
                "odom_x": float(tel.get("odom_x", 0.0)),
                "odom_y": float(tel.get("odom_y", 0.0)),
                "odom_yaw": float(tel.get("odom_yaw", 0.0)),
                "odom_vx": float(tel.get("odom_vx", 0.0)),
                "odom_vy": float(tel.get("odom_vy", 0.0)),
                "lowstate_fresh": bool(ls_fresh),
                "prone_verified": bool(prone),
                "legs_stationary": bool(stationary),
                "posture_busy": bool(self.posture_busy),
            }

    def run_stand_up(self, sleep_fn=time.sleep, mono_fn=time.monotonic) -> tuple[bool, str]:
        """Blocking stand-up FSM sequence (must run in a separate executor thread, never in 50Hz timer)."""
        with self._lock:
            now = mono_fn()
            if self.tel is None or (now - self.tel_rx_mono) > TEL_STALE_S:
                return False, "telemetry stale (>0.5s)"
            fsm = int(self.tel["fsm"])
            if fsm == FSM_ESTOP:
                return False, "robot in ESTOP; refusing automatic stand_up"
            if fsm == FSM_SIT_DOWN:
                return False, "robot in SIT_DOWN; wait for PASSIVE first"
            if fsm == FSM_RL_ACTIVE:
                return True, "already in RL_ACTIVE"
            self.posture_busy = True
            self.raw_vx = self.raw_vy = self.raw_wz = 0.0
            self.last_cmd_mono = 0.0

        try:
            # Stage 1: PASSIVE -> FIX_STAND
            with self._lock:
                fsm = int(self.tel["fsm"]) if self.tel else -1
                if fsm == FSM_PASSIVE:
                    self.mode_cmd = 2
            deadline = mono_fn() + 4.0
            while mono_fn() < deadline:
                with self._lock:
                    fsm = int(self.tel["fsm"]) if self.tel else -1
                    if fsm == FSM_ESTOP:
                        self.mode_cmd = 0
                        return False, "entered ESTOP during FIX_STAND"
                    if fsm == FSM_FIX_STAND:
                        self.mode_cmd = 0
                        break
                    if fsm == FSM_RL_ACTIVE:
                        self.mode_cmd = 0
                        return True, "entered RL_ACTIVE"
                sleep_fn(0.02)
            else:
                with self._lock:
                    self.mode_cmd = 0
                return False, "timeout waiting for FIX_STAND (4s)"

            # Stage 2: FIX_STAND -> RL_ACTIVE
            with self._lock:
                self.mode_cmd = 3
            deadline = mono_fn() + 8.0
            while mono_fn() < deadline:
                with self._lock:
                    fsm = int(self.tel["fsm"]) if self.tel else -1
                    if fsm == FSM_ESTOP:
                        self.mode_cmd = 0
                        return False, "entered ESTOP during RL_ACTIVE transition"
                    if fsm == FSM_RL_ACTIVE:
                        self.mode_cmd = 0
                        break
                sleep_fn(0.02)
            else:
                with self._lock:
                    self.mode_cmd = 0
                return False, "timeout waiting for RL_ACTIVE (8s)"

            sleep_fn(RL_BLEND_WAIT_S)
            return True, "RL_ACTIVE ready"
        finally:
            with self._lock:
                self.mode_cmd = 0
                self.posture_busy = False

    def run_lie_down(self, sleep_fn=time.sleep, mono_fn=time.monotonic) -> tuple[bool, str]:
        """Blocking lie-down FSM sequence with dual hardware prone confirmation."""
        with self._lock:
            now = mono_fn()
            if self.tel is None or (now - self.tel_rx_mono) > TEL_STALE_S:
                return False, "telemetry stale (>0.5s)"
            self.posture_busy = True
            self.raw_vx = self.raw_vy = self.raw_wz = 0.0
            self.last_cmd_mono = 0.0
            fsm = int(self.tel["fsm"])

        try:
            if fsm == FSM_RL_ACTIVE:
                sleep_fn(LIE_DOWN_SETTLE_S)

            with self._lock:
                fsm = int(self.tel["fsm"]) if self.tel else -1
                if fsm in (FSM_FIX_STAND, FSM_RL_ACTIVE):
                    self.mode_cmd = 4

            if fsm in (FSM_FIX_STAND, FSM_RL_ACTIVE):
                deadline = mono_fn() + 4.0
                while mono_fn() < deadline:
                    with self._lock:
                        fsm = int(self.tel["fsm"]) if self.tel else -1
                        if fsm in (FSM_SIT_DOWN, FSM_PASSIVE):
                            self.mode_cmd = 0
                            break
                    sleep_fn(0.02)
                else:
                    with self._lock:
                        self.mode_cmd = 0
                    return False, "timeout waiting for SIT_DOWN/PASSIVE (4s)"

            deadline = mono_fn() + 6.0
            while mono_fn() < deadline:
                with self._lock:
                    fsm = int(self.tel["fsm"]) if self.tel else -1
                    if fsm == FSM_PASSIVE:
                        break
                sleep_fn(0.02)
            else:
                return False, "timeout waiting for PASSIVE (6s)"

            # Dual hardware verification: fresh lowstate, calves <= -2.40, max|dq| <= 0.25 for 0.3s
            hold_since = 0.0
            deadline = mono_fn() + 3.0
            while mono_fn() < deadline:
                now = mono_fn()
                with self._lock:
                    ls_fresh, prone, stationary = check_lowstate_prone_stationary(self.lowstate, now)
                if ls_fresh and prone and stationary:
                    if hold_since == 0.0:
                        hold_since = now
                    if now - hold_since >= PRONE_HOLD_S:
                        return True, "PASSIVE and hardware prone confirmed"
                else:
                    hold_since = 0.0
                sleep_fn(0.02)
            return False, "PASSIVE reached but hardware prone/stationary check failed"
        finally:
            with self._lock:
                self.mode_cmd = 0
                self.posture_busy = False


def check_piper_stowed_for_stand(
    *,
    monitor_url: str | None = None,
    timeout_s: float = 1.5,
    fetch_fn=None,
) -> tuple[bool, str]:
    """底层起立机械臂贴背安全硬联锁：除非显式 GO2_RL_SKIP_ARM_CHECK=1，否则严禁带展臂起立。"""
    if os.environ.get("GO2_RL_SKIP_ARM_CHECK", "").strip().lower() in ("1", "true", "yes"):
        return True, "arm check skipped via GO2_RL_SKIP_ARM_CHECK=1"
    try:
        from piper_return_guard import evaluate_piper_carry_state, fetch_piper_monitor_state
    except ImportError:
        from integration.piper_return_guard import evaluate_piper_carry_state, fetch_piper_monitor_state
    url = monitor_url or os.environ.get("GO2_PIPER_MONITOR_URL", "http://127.0.0.1:18868/api/state")
    data = fetch_fn() if callable(fetch_fn) else fetch_piper_monitor_state(url, timeout_s=timeout_s)
    ok, msg, info = evaluate_piper_carry_state(data, require_payload=False)
    if not ok:
        return False, f"安全联锁阻断起立: {msg} ({json.dumps(info, ensure_ascii=False)})"
    return True, msg


def atomic_write_json(path: Path, payload: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(payload, separators=(",", ":")) + "\n", encoding="utf-8")
    tmp.replace(path)


def run_node(args: argparse.Namespace) -> int:
    import rclpy
    from geometry_msgs.msg import TransformStamped, Twist
    from nav_msgs.msg import Odometry
    from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    from tf2_ros import TransformBroadcaster
    from unitree_go.msg import LowState

    class RlLocomotionBridgeNode(Node):
        def __init__(self) -> None:
            super().__init__("go2_rl_locomotion_bridge")
            self.core = BridgeCore()
            self.board_addr = (args.board_ip, int(args.cmd_port))
            self.state_path = Path(args.state_file)
            self.base_frame = str(args.base_frame)
            self.odom_frame = str(args.odom_frame)
            self.publish_tf = bool(args.publish_tf)
            self._last_status_mono = 0.0

            self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.sock.bind(("0.0.0.0", int(args.tel_port)))
            self.sock.setblocking(False)

            self.io_group = MutuallyExclusiveCallbackGroup()
            self.srv_group = ReentrantCallbackGroup()

            self.odom_pub = self.create_publisher(Odometry, "/odom", 10)
            self.status_pub = self.create_publisher(String, "/go2_rl/status", 10)
            self.tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None

            self.create_subscription(Twist, "/cmd_vel", self._on_cmd_vel, 10, callback_group=self.io_group)
            self.create_subscription(
                LowState, "/lf/lowstate", self._on_lowstate, qos_profile_sensor_data, callback_group=self.io_group
            )
            self.create_service(Trigger, "/go2_rl/stand_up", self._srv_stand_up, callback_group=self.srv_group)
            self.create_service(Trigger, "/go2_rl/lie_down", self._srv_lie_down, callback_group=self.srv_group)
            self.create_service(Trigger, "/go2_rl/stop", self._srv_stop, callback_group=self.srv_group)
            self.create_timer(0.02, self._tick_50hz, callback_group=self.io_group)
            self.get_logger().info(
                f"RL bridge started: {args.board_ip}:{args.cmd_port}/{args.tel_port}, "
                f"frames={self.odom_frame}->{self.base_frame}, publish_tf={self.publish_tf}"
            )

        def _on_cmd_vel(self, msg: Twist) -> None:
            self.core.set_cmd_vel(msg.linear.x, msg.linear.y, msg.angular.z, time.monotonic())

        def _on_lowstate(self, msg: LowState) -> None:
            try:
                pitch_deg = math.degrees(float(msg.imu_state.rpy[1]))
                yaw_rate_rps = float(msg.imu_state.gyroscope[2])
                calf_q = [float(msg.motor_state[i].q) for i in CALF_INDICES]
                leg_dq = [float(msg.motor_state[i].dq) for i in range(12)]
                self.core.update_lowstate(pitch_deg, yaw_rate_rps, calf_q, leg_dq, time.monotonic())
            except Exception:
                return

        def _srv_stop(self, _req: Trigger.Request, resp: Trigger.Response) -> Trigger.Response:
            self.core.emergency_stop_vel()
            resp.success = True
            resp.message = "cmd_vel cleared"
            return resp

        def _srv_stand_up(self, _req: Trigger.Request, resp: Trigger.Response) -> Trigger.Response:
            arm_ok, arm_msg = check_piper_stowed_for_stand()
            if not arm_ok:
                self.get_logger().error(arm_msg)
                resp.success = False
                resp.message = arm_msg
                return resp
            ok, msg = self.core.run_stand_up()
            resp.success = ok
            resp.message = msg
            return resp

        def _srv_lie_down(self, _req: Trigger.Request, resp: Trigger.Response) -> Trigger.Response:
            ok, msg = self.core.run_lie_down()
            resp.success = ok
            resp.message = msg
            return resp

        def _publish_odom(self, snap: dict[str, Any]) -> None:
            stamp = self.get_clock().now().to_msg()
            yaw = float(snap["odom_yaw"])
            qz = math.sin(yaw * 0.5)
            qw = math.cos(yaw * 0.5)
            odom = Odometry()
            odom.header.stamp = stamp
            odom.header.frame_id = self.odom_frame
            odom.child_frame_id = self.base_frame
            odom.pose.pose.position.x = float(snap["odom_x"])
            odom.pose.pose.position.y = float(snap["odom_y"])
            odom.pose.pose.position.z = 0.0
            odom.pose.pose.orientation.z = qz
            odom.pose.pose.orientation.w = qw
            odom.twist.twist.linear.x = float(snap["odom_vx"])
            odom.twist.twist.linear.y = float(snap["odom_vy"])
            yaw_rate = snap.get("yaw_rate_rps")
            odom.twist.twist.angular.z = float(yaw_rate) if yaw_rate is not None else 0.0
            odom.pose.covariance[0] = 0.02
            odom.pose.covariance[7] = 0.02
            odom.pose.covariance[14] = 0.05
            odom.pose.covariance[21] = 0.05
            odom.pose.covariance[28] = 0.05
            odom.pose.covariance[35] = 0.03
            odom.twist.covariance[0] = 0.03
            odom.twist.covariance[7] = 0.03
            odom.twist.covariance[14] = 0.05
            odom.twist.covariance[35] = 0.04
            self.odom_pub.publish(odom)
            if self.tf_broadcaster is not None:
                tf = TransformStamped()
                tf.header.stamp = stamp
                tf.header.frame_id = self.odom_frame
                tf.child_frame_id = self.base_frame
                tf.transform.translation.x = odom.pose.pose.position.x
                tf.transform.translation.y = odom.pose.pose.position.y
                tf.transform.translation.z = 0.0
                tf.transform.rotation.z = qz
                tf.transform.rotation.w = qw
                self.tf_broadcaster.sendTransform(tf)

        def _tick_50hz(self) -> None:
            now_mono = time.monotonic()
            # Drain all pending telemetry packets
            while True:
                try:
                    data, _addr = self.sock.recvfrom(2048)
                except BlockingIOError:
                    break
                except OSError:
                    break
                try:
                    tel = unpack_tel(data)
                except ValueError:
                    continue
                self.core.update_tel(tel, now_mono)

            pkt, _vel, _mc = self.core.next_cmd_packet(now_mono)
            try:
                self.sock.sendto(pkt, self.board_addr)
            except OSError:
                pass

            snap = self.core.snapshot(now_mono, time.time())
            if snap["tel_fresh"]:
                self._publish_odom(snap)
            if now_mono - self._last_status_mono >= 0.09:
                self._last_status_mono = now_mono
                msg = String()
                msg.data = json.dumps(snap, separators=(",", ":"))
                self.status_pub.publish(msg)
                atomic_write_json(self.state_path, snap)

        def close(self) -> None:
            try:
                self.sock.close()
            except OSError:
                pass

    rclpy.init()
    node = RlLocomotionBridgeNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


def run_cli(action: str, state_file: Path) -> int:
    if action == "status":
        if not state_file.is_file():
            print(json.dumps({"ok": False, "error": f"state file missing: {state_file}"}))
            return 1
        print(state_file.read_text(encoding="utf-8").strip())
        return 0
    import rclpy
    from std_srvs.srv import Trigger

    srv_map = {"stand": "/go2_rl/stand_up", "lie": "/go2_rl/lie_down", "stop": "/go2_rl/stop"}
    rclpy.init()
    node = rclpy.create_node("go2_rl_posture_cli")
    try:
        client = node.create_client(Trigger, srv_map[action])
        if not client.wait_for_service(timeout_sec=3.0):
            print(json.dumps({"ok": False, "error": f"service unavailable: {srv_map[action]}"}))
            return 1
        fut = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(node, fut, timeout_sec=20.0)
        if not fut.done() or fut.result() is None:
            print(json.dumps({"ok": False, "error": "service call timed out"}))
            return 1
        res = fut.result()
        print(json.dumps({"ok": bool(res.success), "message": str(res.message)}))
        return 0 if res.success else 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--board-ip", default=DEFAULT_BOARD_IP)
    p.add_argument("--cmd-port", type=int, default=DEFAULT_CMD_PORT)
    p.add_argument("--tel-port", type=int, default=DEFAULT_TEL_PORT)
    p.add_argument("--odom-frame", default="odom")
    p.add_argument("--base-frame", default="base")
    p.add_argument("--state-file", default=str(DEFAULT_STATE_PATH))
    p.add_argument("--publish-tf", dest="publish_tf", action="store_true", default=True)
    p.add_argument("--no-publish-tf", dest="publish_tf", action="store_false")
    p.add_argument("--cli", choices=("status", "stand", "lie", "stop"), default=None)
    return p


def main() -> int:
    args = build_parser().parse_args()
    if args.cli:
        return run_cli(args.cli, Path(args.state_file))
    return run_node(args)


if __name__ == "__main__":
    raise SystemExit(main())

"""Thin, lazy-loaded bridge to the vendored official Unitree SDK2."""

from __future__ import annotations

import math
import sys
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Optional

import numpy as np


POS_STOP_F = 2.146e9
VEL_STOP_F = 16000.0


@dataclass(frozen=True)
class RobotState:
    received_at: float
    q_sdk: np.ndarray
    dq_sdk: np.ndarray
    temperature: np.ndarray
    lost: np.ndarray
    quaternion_wxyz: np.ndarray
    gyro_body: np.ndarray
    power_v: float
    remote_emergency: bool


@dataclass(frozen=True)
class LinkStats:
    valid_samples: int
    crc_errors: int
    malformed_samples: int
    max_valid_gap_s: float
    latest_age_s: float


class Go2SDKBridge:
    def __init__(
        self,
        project_root: Path,
        network_interface: str,
        domain_id: int,
        publish_hz: float,
        state_timeout_s: float,
        damping_kd: float,
    ) -> None:
        vendor = project_root / "vendor" / "unitree_sdk2_python"
        if not vendor.is_dir():
            raise FileNotFoundError(f"缺少内置 Unitree SDK: {vendor}")
        sys.path.insert(0, str(vendor))

        try:
            from unitree_sdk2py.core.channel import (
                ChannelFactoryInitialize,
                ChannelPublisher,
                ChannelSubscriber,
            )
            from unitree_sdk2py.idl.default import unitree_go_msg_dds__LowCmd_
            from unitree_sdk2py.idl.unitree_go.msg.dds_ import LowCmd_, LowState_
            from unitree_sdk2py.utils.crc import CRC
        except ImportError as exc:
            raise RuntimeError(
                "Unitree SDK 依赖未安装。请先运行 ./setup.sh，再用 python3.10 启动。"
            ) from exc

        self._ChannelPublisher = ChannelPublisher
        self._ChannelSubscriber = ChannelSubscriber
        self._LowCmdType = LowCmd_
        self._LowStateType = LowState_
        self._crc = CRC()
        self._cmd = unitree_go_msg_dds__LowCmd_()
        self._init_low_cmd()
        self._damping_kd = float(damping_kd)

        self._state_lock = threading.Lock()
        self._state: Optional[RobotState] = None
        self._valid_state_count = 0
        self._crc_error_count = 0
        self._malformed_state_count = 0
        self._last_valid_state_at: Optional[float] = None
        self._max_valid_state_gap_s = 0.0
        self._command_lock = threading.Lock()
        self._mode = "damping"
        self._desired_q = np.zeros(12, dtype=np.float32)
        self._kp = np.zeros(12, dtype=np.float32)
        self._kd = np.full(12, self._damping_kd, dtype=np.float32)
        self._publisher_thread: Optional[threading.Thread] = None
        self._stop_event = threading.Event()
        self.watchdog_tripped = threading.Event()
        self.watchdog_reason: Optional[str] = None
        self.publisher_fault: Optional[str] = None
        self._publisher_lost_baseline: Optional[np.ndarray] = None

        ChannelFactoryInitialize(domain_id, network_interface)
        self._publisher = None
        self._subscriber = ChannelSubscriber("rt/lowstate", LowState_)
        self._subscriber.Init(self._on_state, 10)

        self._publish_period = 1.0 / publish_hz
        self._state_timeout_s = state_timeout_s

    def _init_low_cmd(self) -> None:
        self._cmd.head[0] = 0xFE
        self._cmd.head[1] = 0xEF
        self._cmd.level_flag = 0xFF
        self._cmd.gpio = 0
        for motor in self._cmd.motor_cmd:
            motor.mode = 0x01
            motor.q = POS_STOP_F
            motor.kp = 0.0
            motor.dq = VEL_STOP_F
            motor.kd = 0.0
            motor.tau = 0.0

    def _on_state(self, msg) -> None:
        now = time.monotonic()
        try:
            if self._crc.Crc(msg) != msg.crc:
                with self._state_lock:
                    self._crc_error_count += 1
                return
            q = np.asarray([msg.motor_state[i].q for i in range(12)], dtype=np.float32)
            dq = np.asarray([msg.motor_state[i].dq for i in range(12)], dtype=np.float32)
            temperature = np.asarray(
                [msg.motor_state[i].temperature for i in range(12)], dtype=np.float32
            )
            lost = np.asarray([msg.motor_state[i].lost for i in range(12)], dtype=np.uint32)
            quat = np.asarray(msg.imu_state.quaternion, dtype=np.float32)
            gyro = np.asarray(msg.imu_state.gyroscope, dtype=np.float32)
            remote = msg.wireless_remote
            # Official packet layout: LT is byte 2 bit 5; B is byte 3 bit 1.
            remote_emergency = bool((remote[2] & 0x20) and (remote[3] & 0x02))
            arrays = (q, dq, temperature, quat, gyro)
            if not all(np.all(np.isfinite(value)) for value in arrays):
                return
            state = RobotState(
                received_at=now,
                q_sdk=q,
                dq_sdk=dq,
                temperature=temperature,
                lost=lost,
                quaternion_wxyz=quat,
                gyro_body=gyro,
                power_v=float(msg.power_v),
                remote_emergency=remote_emergency,
            )
            with self._state_lock:
                if self._last_valid_state_at is not None:
                    self._max_valid_state_gap_s = max(
                        self._max_valid_state_gap_s,
                        now - self._last_valid_state_at,
                    )
                self._last_valid_state_at = now
                self._valid_state_count += 1
                self._state = state
        except Exception:
            # Malformed packets must never replace the last valid state.
            with self._state_lock:
                self._malformed_state_count += 1
            return

    def reset_link_stats(self) -> None:
        with self._state_lock:
            self._valid_state_count = 0
            self._crc_error_count = 0
            self._malformed_state_count = 0
            self._last_valid_state_at = None
            self._max_valid_state_gap_s = 0.0

    def get_link_stats(self) -> LinkStats:
        now = time.monotonic()
        with self._state_lock:
            latest_age = (
                math.inf
                if self._last_valid_state_at is None
                else now - self._last_valid_state_at
            )
            return LinkStats(
                valid_samples=self._valid_state_count,
                crc_errors=self._crc_error_count,
                malformed_samples=self._malformed_state_count,
                max_valid_gap_s=self._max_valid_state_gap_s,
                latest_age_s=latest_age,
            )

    def get_state(self) -> Optional[RobotState]:
        with self._state_lock:
            state = self._state
        if state is None:
            return None
        return RobotState(
            received_at=state.received_at,
            q_sdk=state.q_sdk.copy(),
            dq_sdk=state.dq_sdk.copy(),
            temperature=state.temperature.copy(),
            lost=state.lost.copy(),
            quaternion_wxyz=state.quaternion_wxyz.copy(),
            gyro_body=state.gyro_body.copy(),
            power_v=state.power_v,
            remote_emergency=state.remote_emergency,
        )

    def wait_for_state(self, timeout_s: float) -> RobotState:
        deadline = time.monotonic() + timeout_s
        samples = 0
        last_received = -math.inf
        latest = None
        while time.monotonic() < deadline:
            state = self.get_state()
            if state is not None and state.received_at > last_received:
                latest = state
                last_received = state.received_at
                samples += 1
                if samples >= 10 and time.monotonic() - state.received_at < 0.1:
                    return state
            time.sleep(0.01)
        raise TimeoutError("未收到持续、有效且新鲜的 rt/lowstate；禁止发送低层命令")

    def get_active_motion_mode(self) -> str:
        """Return the active high-level service name without changing robot state."""
        from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import (
            MotionSwitcherClient,
        )

        motion = MotionSwitcherClient()
        motion.SetTimeout(5.0)
        motion.Init()
        code, result = motion.CheckMode()
        if code != 0 or result is None:
            raise RuntimeError(f"MotionSwitcher CheckMode 失败，返回码: {code}")
        return str(result.get("name", ""))

    def stand_down_and_release_motion_mode(self) -> None:
        """Put the robot prone and release the active high-level service."""
        from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import (
            MotionSwitcherClient,
        )

        motion = MotionSwitcherClient()
        motion.SetTimeout(5.0)
        motion.Init()
        name = self.get_active_motion_mode()
        if not name:
            return

        from unitree_sdk2py.go2.sport.sport_client import SportClient

        sport = SportClient()
        sport.SetTimeout(5.0)
        sport.Init()
        for _ in range(5):
            stand_code = sport.StandDown()
            release_code, _ = motion.ReleaseMode()
            time.sleep(1.0)
            check_code, result = motion.CheckMode()
            if check_code == 0 and result is not None and not result.get("name", ""):
                return
            if stand_code != 0 or release_code != 0:
                raise RuntimeError(
                    f"释放高层模式失败: StandDown={stand_code}, ReleaseMode={release_code}"
                )
        raise RuntimeError("5 次尝试后高层运动服务仍未释放；禁止发送 lowcmd")

    def check_or_release_motion_mode(self, auto_release: bool) -> str:
        """Verify exclusive low-level ownership and report the handoff path.

        Returns:
            ``"already_low_level"`` when no high-level service was active, or
            ``"stand_down_released"`` after deliberately commanding StandDown
            and releasing the active high-level service.
        """
        name = self.get_active_motion_mode()
        if not name:
            return "already_low_level"
        if not auto_release:
            raise RuntimeError(
                f"高层运动服务仍在运行: {name!r}。请先在 Unitree App 关闭 sport_mode，"
                "或明确将 AUTO_RELEASE_SPORT_MODE 改为 True。"
            )
        self.stand_down_and_release_motion_mode()
        return "stand_down_released"

    def start_publisher(self) -> None:
        if self._publisher_thread is not None:
            raise RuntimeError("lowcmd 发布线程已经启动")
        self._publisher = self._ChannelPublisher("rt/lowcmd", self._LowCmdType)
        self._publisher.Init()
        # The first matched packet is the official no-position/no-velocity
        # initialization command. Do not apply position control until the
        # lowcmd subscriber has actually matched.
        self._cmd.crc = self._crc.Crc(self._cmd)
        if not self._publisher.Write(self._cmd, timeout=2.0):
            raise RuntimeError("rt/lowcmd 在 2 秒内没有匹配的订阅端；未启动控制")
        self._stop_event.clear()
        self.watchdog_tripped.clear()
        self.watchdog_reason = None
        self.publisher_fault = None
        state = self.get_state()
        if state is None:
            raise RuntimeError("启动 LowCmd 发布前没有有效 LowState")
        self._publisher_lost_baseline = state.lost.copy()
        self._publisher_thread = threading.Thread(
            target=self._publisher_loop, name="go2-lowcmd", daemon=False
        )
        self._publisher_thread.start()

    def set_position(self, q_sdk: np.ndarray, kp: float, kd: float) -> None:
        q = np.asarray(q_sdk, dtype=np.float32)
        if q.shape != (12,) or not np.all(np.isfinite(q)):
            raise ValueError("位置命令无效")
        with self._command_lock:
            self._desired_q = q.copy()
            self._kp.fill(float(kp))
            self._kd.fill(float(kd))
            self._mode = "position"

    def set_damping(self, kd: Optional[float] = None) -> None:
        with self._command_lock:
            self._mode = "damping"
            self._kd.fill(self._damping_kd if kd is None else float(kd))

    def _publisher_loop(self) -> None:
        deadline = time.monotonic()
        while not self._stop_event.is_set():
            try:
                state = self.get_state()
                stale = (
                    state is None
                    or time.monotonic() - state.received_at > self._state_timeout_s
                )
                remote_stop = state is not None and state.remote_emergency
                motor_lost_changed = (
                    state is not None
                    and self._publisher_lost_baseline is not None
                    and not np.array_equal(
                        state.lost, self._publisher_lost_baseline
                    )
                )
                if stale or remote_stop or motor_lost_changed:
                    if not self.watchdog_tripped.is_set():
                        if remote_stop:
                            self.watchdog_reason = "原装遥控器 LT+B 急停"
                        elif motor_lost_changed:
                            self.watchdog_reason = (
                                "MotorState.lost 计数在低层控制期间发生变化："
                                f"baseline={self._publisher_lost_baseline.tolist()}，"
                                f"current={state.lost.tolist()}"
                            )
                        else:
                            age = math.inf if state is None else time.monotonic() - state.received_at
                            self.watchdog_reason = (
                                f"LowState 超时 age={age * 1000.0:.1f}ms "
                                f"(阈值={self._state_timeout_s * 1000.0:.1f}ms)"
                            )
                    self.watchdog_tripped.set()
                    mode = "damping"
                    desired_q = np.zeros(12, dtype=np.float32)
                    kp = np.zeros(12, dtype=np.float32)
                    kd = np.full(12, self._damping_kd, dtype=np.float32)
                else:
                    with self._command_lock:
                        mode = self._mode
                        desired_q = self._desired_q.copy()
                        kp = self._kp.copy()
                        kd = self._kd.copy()

                for i in range(12):
                    motor = self._cmd.motor_cmd[i]
                    motor.mode = 0x01
                    motor.tau = 0.0
                    if mode == "position":
                        motor.q = float(desired_q[i])
                        motor.kp = float(kp[i])
                        motor.dq = 0.0
                        motor.kd = float(kd[i])
                    else:
                        motor.q = POS_STOP_F
                        motor.kp = 0.0
                        motor.dq = 0.0
                        motor.kd = float(kd[i])

                self._cmd.crc = self._crc.Crc(self._cmd)
                if not self._publisher.Write(self._cmd):
                    raise RuntimeError("ChannelPublisher.Write 返回失败")
            except Exception as exc:
                self.publisher_fault = f"{type(exc).__name__}: {exc}"
                self.watchdog_reason = f"LowCmd 发布异常: {self.publisher_fault}"
                self.watchdog_tripped.set()
                # The publisher itself failed, so further writes are not
                # assumed safe. The main controller observes the fault and
                # exits; the robot-side lowcmd watchdog remains the last layer.
                return
            deadline += self._publish_period
            delay = deadline - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            elif delay < -0.05:
                deadline = time.monotonic()

    def stop(self, damping_seconds: float = 1.0) -> None:
        if self._publisher_thread is None:
            return
        self.set_damping()
        time.sleep(max(0.0, damping_seconds))
        self._stop_event.set()
        self._publisher_thread.join(timeout=2.0)
        self._publisher_thread = None
        self._publisher_lost_baseline = None

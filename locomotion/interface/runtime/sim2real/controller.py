"""Reusable, non-interactive Go2 policy controller.

The public controller owns one long-lived DDS/policy session.  The first
``command(vx, wz)`` call starts the session and performs the required handoff;
later calls only update the policy command.  No terminal confirmation or
keyboard input is used by this module.
"""

from __future__ import annotations

import csv
import fcntl
import math
import threading
import time
from dataclasses import dataclass, replace
from enum import Enum
from pathlib import Path
from typing import Callable, Optional, TextIO

import numpy as np

from .contract import (
    DEFAULT_Q,
    POLICY_CONTRACT,
    SAFE_Q_MAX,
    SAFE_Q_MIN,
    joint_target_to_equivalent_action,
    policy_to_sdk,
    raw_action_to_joint_target,
    sdk_to_policy,
)
from .policy import (
    NumpyPolicy,
    build_observation,
    projected_gravity_from_wxyz,
    slew_velocity_command,
)
from .runner import (
    HARNESS_MAX_FORWARD_VX,
    HARNESS_MAX_YAW_WZ,
    RunConfig,
    _ping,
    _policy_shadow_precheck,
    _print_state,
    _qualify_lowstate_link,
    _ramp_position,
    _run_fix_stand,
    _validate_config,
    _validate_fix_stand_start,
    _validate_sim2sim_gate,
    _validate_state,
    _wait_for_stand_convergence,
    _wait_for_stationary_state,
    _write_policy_log_metadata,
)
from .sdk_bridge import Go2SDKBridge, RobotState


DIRECT_READY_MAX_TILT_DEG = 20.0
DIRECT_READY_MAX_GYRO_RAD_S = 1.0
DIRECT_READY_CONSECUTIVE_SAMPLES = 10
DEFAULT_COMMAND_TIMEOUT_S = 0.5


class ControllerPhase(str, Enum):
    CREATED = "created"
    CONNECTING = "connecting"
    CHECKING = "checking"
    INITIALIZING = "initializing"
    STARTING_POLICY = "starting_policy"
    RUNNING = "running"
    STOPPING = "stopping"
    STOPPED = "stopped"
    FAULT = "fault"


@dataclass(frozen=True)
class ReadinessAssessment:
    ready: bool
    reasons: tuple[str, ...]
    max_q_error_rad: float
    max_dq_rad_s: float
    tilt_deg: float


@dataclass(frozen=True)
class VelocityCommand:
    requested_vx: float
    requested_wz: float
    applied_vx: float
    applied_wz: float
    clipped: bool


@dataclass(frozen=True)
class ControlStatus:
    phase: ControllerPhase
    message: str
    running: bool
    initialized_this_start: bool
    direct_handoff: bool
    active_motion_mode: str
    requested_vx: float
    requested_wz: float
    applied_vx: float
    applied_wz: float
    command_timed_out: bool
    command_age_s: float
    max_q_error_rad: Optional[float]
    max_dq_rad_s: Optional[float]
    tilt_deg: Optional[float]
    max_temperature_c: Optional[float]
    lowstate_age_s: Optional[float]
    log_path: Optional[str]
    error: Optional[str]


StatusCallback = Callable[[ControlStatus], None]


def assess_direct_control_state(
    state: RobotState,
    config: RunConfig,
    *,
    now: Optional[float] = None,
) -> ReadinessAssessment:
    """Classify whether LowCmd may hand directly to the policy standing pose."""
    now = time.monotonic() if now is None else float(now)
    q_policy = sdk_to_policy(state.q_sdk)
    max_q_error = float(np.max(np.abs(q_policy - DEFAULT_Q)))
    max_dq = float(np.max(np.abs(state.dq_sdk)))
    gravity = projected_gravity_from_wxyz(state.quaternion_wxyz)
    tilt = math.degrees(math.acos(float(np.clip(-gravity[2], -1.0, 1.0))))
    max_gyro = float(np.max(np.abs(state.gyro_body)))
    reasons: list[str] = []
    if now - state.received_at > config.state_timeout_seconds:
        reasons.append("LowState 不新鲜")
    if state.remote_emergency:
        reasons.append("遥控器急停仍被按下")
    if np.any(q_policy < SAFE_Q_MIN) or np.any(q_policy > SAFE_Q_MAX):
        reasons.append("实体关节不在策略安全范围")
    if max_q_error > config.stand_convergence_q_tolerance_rad:
        reasons.append(
            f"站姿误差 {max_q_error:.3f}rad 超过 "
            f"{config.stand_convergence_q_tolerance_rad:.3f}rad"
        )
    if max_dq > config.stand_convergence_dq_tolerance_rad_s:
        reasons.append(
            f"关节仍在运动 {max_dq:.3f}rad/s"
        )
    direct_tilt_limit = min(config.max_tilt_degrees, DIRECT_READY_MAX_TILT_DEG)
    if tilt > direct_tilt_limit:
        reasons.append(f"机身倾角 {tilt:.1f}° 超过直接接管限制 {direct_tilt_limit:.1f}°")
    if max_gyro > DIRECT_READY_MAX_GYRO_RAD_S:
        reasons.append(f"机身角速度 {max_gyro:.2f}rad/s 过大")
    return ReadinessAssessment(
        ready=not reasons,
        reasons=tuple(reasons),
        max_q_error_rad=max_q_error,
        max_dq_rad_s=max_dq,
        tilt_deg=tilt,
    )


class Go2PolicyController:
    """Programmatic velocity interface for the trained Go2 policy.

    ``start()`` is idempotent.  ``command(vx, wz)`` automatically calls it on
    the first use, then updates only forward velocity and yaw rate.  Lateral
    velocity is always zero.
    """

    def __init__(
        self,
        config: RunConfig,
        *,
        safety_confirmed: bool = False,
        command_timeout_s: float = DEFAULT_COMMAND_TIMEOUT_S,
        on_status: Optional[StatusCallback] = None,
    ) -> None:
        self.config = replace(config, command_mode="external")
        if self.config.run_mode == "harness_control":
            self.config = replace(
                self.config,
                command_vx_limit=min(
                    self.config.command_vx_limit, HARNESS_MAX_FORWARD_VX
                ),
                command_wz_limit=min(
                    self.config.command_wz_limit, HARNESS_MAX_YAW_WZ
                ),
            )
        if not 0.1 <= command_timeout_s <= 5.0:
            raise ValueError("command_timeout_s 必须在 0.1 到 5.0 秒之间")
        self.safety_confirmed = bool(safety_confirmed)
        self.command_timeout_s = float(command_timeout_s)
        self.on_status = on_status

        self._lifecycle_lock = threading.RLock()
        self._data_lock = threading.Lock()
        self._phase = ControllerPhase.CREATED
        self._message = "控制器尚未启动"
        self._error: Optional[str] = None
        self._initialized_this_start = False
        self._direct_handoff = False
        self._active_motion_mode = ""
        self._requested = np.zeros(2, dtype=np.float32)
        self._applied = np.zeros(2, dtype=np.float32)
        self._command_updated_at = time.monotonic()
        self._command_timed_out = False
        self._latest_state: Optional[RobotState] = None
        self._log_path: Optional[Path] = None

        self._bridge: Optional[Go2SDKBridge] = None
        self._policy: Optional[NumpyPolicy] = None
        self._policy_thread: Optional[threading.Thread] = None
        self._loop_stop = threading.Event()
        self._instance_lock_file: Optional[TextIO] = None

    @property
    def is_running(self) -> bool:
        with self._data_lock:
            return self._phase == ControllerPhase.RUNNING

    def _set_phase(
        self,
        phase: ControllerPhase,
        message: str,
        *,
        error: Optional[str] = None,
    ) -> None:
        with self._data_lock:
            self._phase = phase
            self._message = message
            self._error = error
        self._notify_status()

    def _notify_status(self) -> None:
        callback = self.on_status
        if callback is None:
            return
        try:
            callback(self.get_status())
        except Exception:
            # User reporting code must never break the 50 Hz policy loop.
            return

    def _record_state(self, state: RobotState) -> None:
        with self._data_lock:
            self._latest_state = state

    def get_status(self) -> ControlStatus:
        now = time.monotonic()
        with self._data_lock:
            state = self._latest_state
            requested = self._requested.copy()
            applied = self._applied.copy()
            age = max(0.0, now - self._command_updated_at)
            phase = self._phase
            message = self._message
            error = self._error
            initialized = self._initialized_this_start
            direct = self._direct_handoff
            active_mode = self._active_motion_mode
            timed_out = self._command_timed_out
            log_path = None if self._log_path is None else str(self._log_path)
        if state is None:
            q_error = max_dq = tilt = temperature = lowstate_age = None
        else:
            assessment = assess_direct_control_state(state, self.config, now=now)
            q_error = assessment.max_q_error_rad
            max_dq = assessment.max_dq_rad_s
            tilt = assessment.tilt_deg
            temperature = float(np.max(state.temperature))
            lowstate_age = max(0.0, now - state.received_at)
        return ControlStatus(
            phase=phase,
            message=message,
            running=phase == ControllerPhase.RUNNING,
            initialized_this_start=initialized,
            direct_handoff=direct,
            active_motion_mode=active_mode,
            requested_vx=float(requested[0]),
            requested_wz=float(requested[1]),
            applied_vx=float(applied[0]),
            applied_wz=float(applied[1]),
            command_timed_out=timed_out,
            command_age_s=age,
            max_q_error_rad=q_error,
            max_dq_rad_s=max_dq,
            tilt_deg=tilt,
            max_temperature_c=temperature,
            lowstate_age_s=lowstate_age,
            log_path=log_path,
            error=error,
        )

    def _acquire_instance_lock(self) -> None:
        lock_path = self.config.project_root / "logs" / "go2_policy_controller.lock"
        lock_path.parent.mkdir(parents=True, exist_ok=True)
        stream = lock_path.open("a+", encoding="utf-8")
        try:
            fcntl.flock(stream.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            stream.close()
            raise RuntimeError("本机已有一个 Go2 policy 控制器实例在运行") from exc
        self._instance_lock_file = stream

    def _release_instance_lock(self) -> None:
        stream = self._instance_lock_file
        self._instance_lock_file = None
        if stream is None:
            return
        try:
            fcntl.flock(stream.fileno(), fcntl.LOCK_UN)
        finally:
            stream.close()

    def _observe_direct_readiness(
        self,
        bridge: Go2SDKBridge,
        timeout_s: float = 0.8,
    ) -> tuple[bool, RobotState, ReadinessAssessment]:
        deadline = time.monotonic() + timeout_s
        consecutive = 0
        last_received_at = -math.inf
        latest_state: Optional[RobotState] = None
        latest_assessment: Optional[ReadinessAssessment] = None
        while time.monotonic() < deadline:
            state = bridge.get_state()
            if state is None or state.received_at <= last_received_at:
                time.sleep(0.005)
                continue
            last_received_at = state.received_at
            _validate_state(state, self.config)
            assessment = assess_direct_control_state(state, self.config)
            latest_state = state
            latest_assessment = assessment
            self._record_state(state)
            consecutive = consecutive + 1 if assessment.ready else 0
            if consecutive >= DIRECT_READY_CONSECUTIVE_SAMPLES:
                return True, state, assessment
        if latest_state is None or latest_assessment is None:
            raise RuntimeError("检查直接接管状态时没有收到新的 LowState")
        return False, latest_state, latest_assessment

    def start(self) -> ControlStatus:
        """Connect and start policy control, initializing only when required."""
        with self._lifecycle_lock:
            if self.is_running:
                return self.get_status()
            if self._phase not in {
                ControllerPhase.CREATED,
                ControllerPhase.STOPPED,
            }:
                raise RuntimeError(
                    f"控制器当前状态 {self._phase.value!r} 不能启动；"
                    "fault 后请创建新实例"
                )
            if self.config.run_mode not in {"control", "harness_control"}:
                raise ValueError("接口控制器只允许 control 或 harness_control 模式")
            if self.config.require_supported_robot and not self.safety_confirmed:
                raise RuntimeError(
                    "REQUIRE_SUPPORTED_ROBOT=True：构造控制器时必须明确传入 "
                    "safety_confirmed=True，确认吊架/安全区/急停均已就绪"
                )

            self._set_phase(ControllerPhase.CHECKING, "校验配置和 MuJoCo 门禁")
            bridge: Optional[Go2SDKBridge] = None
            publisher_started = False
            try:
                if self.config.run_mode == "control":
                    _validate_sim2sim_gate(self.config)
                else:
                    _validate_sim2sim_gate(
                        self.config, allow_fidelity_failure=True
                    )
                _validate_config(self.config)
                self._acquire_instance_lock()

                self._set_phase(
                    ControllerPhase.CONNECTING,
                    f"连接 {self.config.network_interface}；{_ping(self.config.robot_ip)}",
                )
                policy = NumpyPolicy(
                    self.config.project_root / "models" / "go2_mlp_policy_weights.npz",
                    self.config.project_root / "models" / "go2_mlp_policy.pt",
                )
                bridge = Go2SDKBridge(
                    self.config.project_root,
                    self.config.network_interface,
                    self.config.domain_id,
                    publish_hz=500.0,
                    state_timeout_s=self.config.state_timeout_seconds,
                    damping_kd=self.config.damping_kd,
                )
                self._policy = policy
                self._bridge = bridge

                state = bridge.wait_for_state(timeout_s=10.0)
                _validate_state(state, self.config)
                self._record_state(state)
                _print_state(state)
                _qualify_lowstate_link(bridge, self.config)

                active_mode = bridge.get_active_motion_mode()
                with self._data_lock:
                    self._active_motion_mode = active_mode
                direct_ready = False
                assessment: Optional[ReadinessAssessment] = None
                if not active_mode:
                    direct_ready, state, assessment = self._observe_direct_readiness(
                        bridge
                    )
                if state.remote_emergency:
                    raise RuntimeError("原装遥控器 LT+B 急停仍被按下，拒绝接管")

                if active_mode:
                    if not self.config.auto_release_sport_mode:
                        raise RuntimeError(
                            f"高层运动服务仍在运行: {active_mode!r}；"
                            "AUTO_RELEASE_SPORT_MODE=False"
                        )
                    self._set_phase(
                        ControllerPhase.INITIALIZING,
                        f"高层服务 {active_mode!r} 占用控制权，自动 StandDown/ReleaseMode",
                    )
                    bridge.stand_down_and_release_motion_mode()
                    state = bridge.wait_for_state(timeout_s=3.0)
                    state = _wait_for_stationary_state(bridge, self.config)
                    self._record_state(state)
                elif not direct_ready:
                    detail = "；".join(assessment.reasons) if assessment else "状态未知"
                    self._set_phase(
                        ControllerPhase.INITIALIZING,
                        f"当前低层状态不能直接接管，执行自动 FixStand：{detail}",
                    )
                else:
                    self._set_phase(
                        ControllerPhase.STARTING_POLICY,
                        "检测到稳定训练站姿，跳过 StandDown 和三阶段 FixStand",
                    )

                needs_initialization = not direct_ready
                with self._data_lock:
                    self._initialized_this_start = needs_initialization
                    self._direct_handoff = direct_ready
                if needs_initialization:
                    _validate_state(state, self.config)
                    _validate_fix_stand_start(state)

                # Configure a zero-error hold before the 500 Hz thread starts.
                bridge.set_position(
                    state.q_sdk,
                    kp=min(self.config.kp, 10.0),
                    kd=max(self.config.kd, 1.0),
                )
                bridge.start_publisher()
                publisher_started = True
                time.sleep(0.2 if direct_ready else 1.0)
                if needs_initialization:
                    _run_fix_stand(bridge, state.q_sdk, self.config)
                else:
                    # This is only a short, continuous ownership handoff; it
                    # does not send the robot through prone/crouch waypoints.
                    _ramp_position(
                        bridge,
                        state.q_sdk,
                        policy_to_sdk(DEFAULT_Q),
                        max(0.2, self.config.policy_blend_seconds),
                        self.config.kp,
                        max(self.config.kd, 1.0),
                        self.config,
                    )
                _wait_for_stand_convergence(bridge, self.config)

                self._set_phase(
                    ControllerPhase.STARTING_POLICY,
                    "执行保持位置刚度的 policy 影子预检",
                )
                _policy_shadow_precheck(bridge, policy, self.config)
                self._loop_stop.clear()
                with self._data_lock:
                    self._requested.fill(0.0)
                    self._applied.fill(0.0)
                    self._command_updated_at = time.monotonic()
                    self._command_timed_out = False
                    self._error = None
                self._policy_thread = threading.Thread(
                    target=self._policy_loop,
                    name="go2-policy-api",
                    daemon=False,
                )
                self._set_phase(
                    ControllerPhase.RUNNING,
                    "policy 已接管；等待 vx/wz 接口命令",
                )
                self._policy_thread.start()
                return self.get_status()
            except Exception as exc:
                if bridge is not None and publisher_started:
                    bridge.stop(damping_seconds=1.0)
                self._release_instance_lock()
                self._set_phase(
                    ControllerPhase.FAULT,
                    "控制器启动失败并已进入阻尼停止",
                    error=f"{type(exc).__name__}: {exc}",
                )
                raise

    def _read_command(self, now: float) -> tuple[np.ndarray, bool]:
        with self._data_lock:
            age = now - self._command_updated_at
            timed_out = age > self.command_timeout_s
            requested = self._requested.copy()
        if timed_out:
            command = np.zeros(3, dtype=np.float32)
        else:
            command = np.asarray(
                [requested[0], 0.0, requested[1]], dtype=np.float32
            )
        with self._data_lock:
            self._command_timed_out = timed_out
        return command, timed_out

    def _policy_loop(self) -> None:
        bridge = self._bridge
        policy = self._policy
        if bridge is None or policy is None:
            self._set_phase(
                ControllerPhase.FAULT,
                "policy 线程缺少 bridge/policy",
                error="internal initialization error",
            )
            return
        previous_applied_action = np.zeros(12, dtype=np.float32)
        applied_command = np.zeros(3, dtype=np.float32)
        target_policy = DEFAULT_Q.copy()
        period = 1.0 / POLICY_CONTRACT.policy_hz
        start = time.monotonic()
        deadline = start
        log_path = (
            self.config.project_root
            / "logs"
            / time.strftime("go2_api_%Y%m%d_%H%M%S.csv")
        )
        log_path.parent.mkdir(parents=True, exist_ok=True)
        _write_policy_log_metadata(log_path)
        with self._data_lock:
            self._log_path = log_path
        try:
            with log_path.open("w", newline="", encoding="utf-8") as log_file:
                writer = csv.writer(log_file)
                writer.writerow(
                    ["event", "monotonic_s", "vx", "vy", "wz", "command_timeout"]
                    + [f"obs_{i}" for i in range(45)]
                    + [f"raw_action_{i}" for i in range(12)]
                    + [f"q_target_{i}" for i in range(12)]
                )
                tick = 0
                while not self._loop_stop.is_set():
                    now = time.monotonic()
                    state = bridge.get_state()
                    if state is None or now - state.received_at > self.config.state_timeout_seconds:
                        raise RuntimeError("LowState 超时")
                    _validate_state(state, self.config)
                    self._record_state(state)
                    if bridge.watchdog_tripped.is_set():
                        reason = (
                            bridge.watchdog_reason
                            or bridge.publisher_fault
                            or "未知原因"
                        )
                        raise RuntimeError(f"通信 watchdog 已触发: {reason}")

                    command_target, timed_out = self._read_command(now)
                    applied_command = slew_velocity_command(
                        applied_command,
                        command_target,
                        dt=period,
                        linear_rate=self.config.command_linear_slew_rate,
                        yaw_rate=self.config.command_yaw_slew_rate,
                    )
                    command = applied_command
                    with self._data_lock:
                        self._applied[:] = [command[0], command[2]]
                    q_policy = sdk_to_policy(state.q_sdk)
                    dq_policy = sdk_to_policy(state.dq_sdk)
                    observation = build_observation(
                        state.gyro_body,
                        state.quaternion_wxyz,
                        command,
                        q_policy,
                        dq_policy,
                        previous_applied_action,
                    )
                    raw_action = policy.infer(observation)
                    raw_action_max = float(np.max(np.abs(raw_action)))
                    if raw_action_max > self.config.action_abort_limit:
                        writer.writerow(
                            [
                                "action_abort",
                                now,
                                *command,
                                timed_out,
                                *observation,
                                *raw_action,
                                *target_policy,
                            ]
                        )
                        log_file.flush()
                        raise RuntimeError(
                            f"策略输出 {raw_action_max:.3f} 超过终止阈值 "
                            f"{self.config.action_abort_limit:.3f}"
                        )

                    safe_action = np.clip(
                        raw_action,
                        -self.config.action_command_limit,
                        self.config.action_command_limit,
                    )
                    blend = min(
                        1.0,
                        (now - start) / self.config.policy_blend_seconds,
                    )
                    desired_policy = raw_action_to_joint_target(safe_action)
                    desired_policy = DEFAULT_Q + blend * (
                        desired_policy - DEFAULT_Q
                    )
                    desired_policy = np.clip(
                        desired_policy, SAFE_Q_MIN, SAFE_Q_MAX
                    )
                    delta = np.clip(
                        desired_policy - target_policy,
                        -self.config.max_q_step_per_policy_tick,
                        self.config.max_q_step_per_policy_tick,
                    )
                    target_policy = target_policy + delta
                    handover_kd = self.config.kd + (1.0 - blend) * (
                        self.config.policy_handover_kd - self.config.kd
                    )
                    if self._loop_stop.is_set():
                        break
                    bridge.set_position(
                        policy_to_sdk(target_policy),
                        self.config.kp,
                        handover_kd,
                    )
                    previous_applied_action = (
                        raw_action
                        if blend >= 1.0
                        else joint_target_to_equivalent_action(target_policy)
                    )

                    if tick % 5 == 0:
                        writer.writerow(
                            [
                                "tick",
                                now,
                                *command,
                                timed_out,
                                *observation,
                                *raw_action,
                                *target_policy,
                            ]
                        )
                        log_file.flush()
                    if tick % 25 == 0:
                        self._notify_status()
                    tick += 1
                    deadline += period
                    delay = deadline - time.monotonic()
                    if delay > 0.0:
                        time.sleep(delay)
                    elif delay < -0.1:
                        raise RuntimeError(
                            f"策略循环严重超时: {-delay * 1000.0:.1f} ms"
                        )
        except Exception as exc:
            self._loop_stop.set()
            bridge.stop(damping_seconds=1.0)
            self._release_instance_lock()
            self._set_phase(
                ControllerPhase.FAULT,
                "policy 控制故障，已进入阻尼停止",
                error=f"{type(exc).__name__}: {exc}",
            )

    def set_velocity(self, vx: float, wz: float) -> VelocityCommand:
        """Update forward velocity and yaw rate; callers should refresh at >= 2 Hz."""
        if not self.is_running:
            raise RuntimeError("policy 尚未运行；请先调用 start() 或 command()")
        requested = np.asarray([vx, wz], dtype=np.float64)
        if not np.all(np.isfinite(requested)):
            raise ValueError("vx/wz 必须是有限数值")
        applied = np.clip(
            requested,
            [-self.config.command_vx_limit, -self.config.command_wz_limit],
            [self.config.command_vx_limit, self.config.command_wz_limit],
        ).astype(np.float32)
        clipped = bool(
            requested[0] < -self.config.command_vx_limit
            or requested[0] > self.config.command_vx_limit
            or requested[1] < -self.config.command_wz_limit
            or requested[1] > self.config.command_wz_limit
        )
        with self._data_lock:
            self._requested[:] = applied
            self._applied[:] = applied
            self._command_updated_at = time.monotonic()
            self._command_timed_out = False
        result = VelocityCommand(
            requested_vx=float(requested[0]),
            requested_wz=float(requested[1]),
            applied_vx=float(applied[0]),
            applied_wz=float(applied[1]),
            clipped=clipped,
        )
        self._notify_status()
        return result

    def command(self, vx: float, wz: float) -> VelocityCommand:
        """Start on first use, then apply a velocity command."""
        if not self.is_running:
            self.start()
        return self.set_velocity(vx, wz)

    def stop_motion(self) -> VelocityCommand:
        """Set vx=wz=0 while keeping policy position control and standing."""
        return self.set_velocity(0.0, 0.0)

    def shutdown(self, *, damping_seconds: float = 1.0) -> None:
        """End LowCmd ownership in damping mode; the robot may become soft."""
        with self._lifecycle_lock:
            if self._phase in {ControllerPhase.CREATED, ControllerPhase.STOPPED}:
                self._release_instance_lock()
                return
            self._set_phase(
                ControllerPhase.STOPPING,
                "速度已归零，准备退出 policy 并进入阻尼",
            )
            with self._data_lock:
                self._requested.fill(0.0)
                self._command_updated_at = time.monotonic()
            time.sleep(0.1)
            self._loop_stop.set()
            thread = self._policy_thread
            if thread is not None and thread is not threading.current_thread():
                thread.join(timeout=2.0)
            self._policy_thread = None
            bridge = self._bridge
            if bridge is not None:
                bridge.stop(damping_seconds=damping_seconds)
            self._release_instance_lock()
            self._set_phase(
                ControllerPhase.STOPPED,
                "LowCmd 已停止；机器人处于被动阻尼状态",
            )

    def emergency_stop(self) -> None:
        """Immediately request damping and stop the controller session."""
        self._loop_stop.set()
        bridge = self._bridge
        if bridge is not None:
            bridge.set_damping()
        self.shutdown(damping_seconds=1.0)

    def __enter__(self) -> "Go2PolicyController":
        self.start()
        return self

    def __exit__(self, exc_type, exc, traceback) -> None:
        self.shutdown()


__all__ = [
    "ControlStatus",
    "ControllerPhase",
    "Go2PolicyController",
    "ReadinessAssessment",
    "StatusCallback",
    "VelocityCommand",
    "assess_direct_control_state",
]

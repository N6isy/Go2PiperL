"""Programmatic Go2 velocity control with a small, stable public API.

Importing this module never opens DDS or sends a robot command.  Call
``create_go2_controller(config)`` and then ``start()`` or ``send_velocity()``.
The audited deployment implementation is loaded lazily from ``runtime/``.
"""

from __future__ import annotations

import dataclasses
import importlib
import math
from dataclasses import dataclass, replace
from pathlib import Path
import sys
import threading
import time
from typing import Any


_INTERFACE_ROOT = Path(__file__).resolve().parent
_RUNTIME_ROOT = _INTERFACE_ROOT / "runtime"
_RUNTIME_MODULES: tuple[Any, Any] | None = None


@dataclass(frozen=True)
class Go2ControlConfig:
    """Configuration for one real-robot policy-control session.

    ``harness_control`` permits Wi-Fi only for a supported/raised smoke test.
    ``control`` is the formal ground-test mode and the runtime rejects wireless
    interfaces.  ``safety_confirmed`` must be explicitly set after the physical
    support, clear area, remote emergency stop, and operator are ready.
    """

    network_interface: str
    robot_ip: str = "192.168.123.20"
    domain_id: int = 0
    run_mode: str = "harness_control"
    safety_confirmed: bool = False
    command_timeout_s: float = 0.5
    policy_settle_seconds: float = 3.0
    close_zero_hold_seconds: float = 1.0
    max_forward_mps: float = 0.5
    max_yaw_rate_rps: float = 0.3

    def validate(self) -> None:
        if not self.network_interface.strip():
            raise ValueError("network_interface 不能为空")
        if self.run_mode not in {"harness_control", "control"}:
            raise ValueError("run_mode 必须为 'harness_control' 或 'control'")
        if self.domain_id < 0:
            raise ValueError("domain_id 不能为负数")
        if not 0.1 <= self.command_timeout_s <= 5.0:
            raise ValueError("command_timeout_s 必须在 0.1 到 5.0 秒之间")
        if not 0.0 <= self.policy_settle_seconds <= 10.0:
            raise ValueError("policy_settle_seconds 必须在 0 到 10 秒之间")
        if not 0.0 <= self.close_zero_hold_seconds <= 5.0:
            raise ValueError("close_zero_hold_seconds 必须在 0 到 5 秒之间")
        if not 0.0 < self.max_forward_mps <= 0.5:
            raise ValueError("max_forward_mps 必须在 (0, 0.5] m/s 内")
        if not 0.0 < self.max_yaw_rate_rps <= 0.3:
            raise ValueError("max_yaw_rate_rps 必须在 (0, 0.3] rad/s 内")


def _load_runtime_modules() -> tuple[Any, Any]:
    global _RUNTIME_MODULES
    if _RUNTIME_MODULES is not None:
        return _RUNTIME_MODULES
    if not (_RUNTIME_ROOT / "run_go2_policy.py").is_file():
        raise FileNotFoundError(f"缺少内置 Go2 policy runtime: {_RUNTIME_ROOT}")
    runtime_path = str(_RUNTIME_ROOT)
    if runtime_path not in sys.path:
        sys.path.insert(0, runtime_path)
    launcher = importlib.import_module("run_go2_policy")
    controller_module = importlib.import_module("sim2real.controller")
    launcher_path = Path(launcher.__file__).resolve()
    controller_path = Path(controller_module.__file__).resolve()
    if (
        _RUNTIME_ROOT not in launcher_path.parents
        or _RUNTIME_ROOT not in controller_path.parents
    ):
        raise RuntimeError(
            "当前 Python 进程已加载另一个 run_go2_policy 模块；"
            "请在干净进程中导入 locomotion.interface"
        )
    _RUNTIME_MODULES = launcher, controller_module
    return _RUNTIME_MODULES


def _build_runtime_controller(config: Go2ControlConfig) -> Any:
    launcher, controller_module = _load_runtime_modules()
    runtime_config = launcher.build_config()
    overrides: dict[str, Any] = {
        "run_mode": config.run_mode,
        "network_interface": config.network_interface,
        "robot_ip": config.robot_ip,
        "domain_id": config.domain_id,
        "command_mode": "external",
        "command_vx_limit": min(
            runtime_config.command_vx_limit, config.max_forward_mps
        ),
        "command_wz_limit": min(
            runtime_config.command_wz_limit, config.max_yaw_rate_rps
        ),
    }
    if config.run_mode == "control":
        # The bundled launcher defaults to harness tolerances.  Formal control
        # must use the stricter values enforced by the audited runtime.
        overrides.update(
            max_lowstate_gap_seconds=min(
                runtime_config.max_lowstate_gap_seconds, 0.05
            ),
            stand_convergence_q_tolerance_rad=min(
                runtime_config.stand_convergence_q_tolerance_rad, 0.25
            ),
        )
    runtime_config = replace(runtime_config, **overrides)
    return controller_module.Go2PolicyController(
        runtime_config,
        safety_confirmed=config.safety_confirmed,
        command_timeout_s=config.command_timeout_s,
    )


def _status_to_dict(raw_status: Any) -> dict[str, object]:
    if dataclasses.is_dataclass(raw_status):
        payload = dataclasses.asdict(raw_status)
    elif hasattr(raw_status, "__dict__"):
        payload = dict(vars(raw_status))
    else:
        raise TypeError(f"无法转换底层状态类型: {type(raw_status).__name__}")
    for key, value in tuple(payload.items()):
        if hasattr(value, "value"):
            payload[key] = value.value
    return payload


class Go2LocomotionInterface:
    """One long-lived Go2 policy session.

    The first ``start()`` performs readiness detection and only runs the prone
    to trained-standing initialization when required by the observed robot
    state.  Policy takeover is followed by a configurable zero-command settle
    window before external velocity is accepted.
    """

    def __init__(self, config: Go2ControlConfig) -> None:
        config.validate()
        self.config = config
        self._lock = threading.RLock()
        self._controller: Any | None = None
        self._stop_latched = False
        self._stop_reason: str | None = None
        self._settled = False

    def start(self) -> dict[str, object]:
        """Start policy control and hold zero velocity during handover."""
        with self._lock:
            if self._stop_latched:
                raise RuntimeError(
                    "停止已锁存；请调用 reset_stop() 后再启动新命令"
                )
            if self._controller is None:
                self._controller = _build_runtime_controller(self.config)
            if self._controller.is_running and self._settled:
                return self.status()
            self._controller.start()
            self._controller.stop_motion()
            deadline = time.monotonic() + self.config.policy_settle_seconds
            while time.monotonic() < deadline:
                raw = self._controller.get_status()
                phase = getattr(raw.phase, "value", raw.phase)
                if phase == "fault":
                    raise RuntimeError(raw.error or "policy 在零速稳定阶段发生故障")
                self._controller.stop_motion()
                time.sleep(min(0.05, max(0.0, deadline - time.monotonic())))
            self._settled = True
            return self.status()

    def send_velocity(
        self,
        vx_mps: float,
        vy_mps: float,
        wz_rps: float,
    ) -> dict[str, object]:
        """Update the body-frame velocity command in SI units.

        This checkpoint supports forward velocity and yaw only.  Non-zero
        lateral velocity is rejected explicitly instead of being discarded.
        Refresh this call faster than ``command_timeout_s``.
        """
        values = (float(vx_mps), float(vy_mps), float(wz_rps))
        if not all(math.isfinite(value) for value in values):
            raise ValueError("vx/vy/wz 必须为有限数值")
        if abs(values[1]) > 1e-6:
            raise ValueError("当前 policy 不支持横移：vy_mps 必须为 0")
        with self._lock:
            if self._stop_latched:
                raise RuntimeError(
                    f"停止已锁存，拒绝运动命令: {self._stop_reason or 'unspecified'}"
                )
            self.start()
            result = self._controller.set_velocity(values[0], values[2])
            return {
                "requested_vx_mps": result.requested_vx,
                "requested_vy_mps": 0.0,
                "requested_wz_rps": result.requested_wz,
                "applied_vx_mps": result.applied_vx,
                "applied_vy_mps": 0.0,
                "applied_wz_rps": result.applied_wz,
                "clipped": result.clipped,
            }

    def stop(self, reason: str) -> None:
        """Latch zero velocity while keeping policy position control active."""
        with self._lock:
            self._stop_latched = True
            self._stop_reason = str(reason) or "unspecified_stop"
            if self._controller is not None and self._controller.is_running:
                self._controller.stop_motion()

    def reset_stop(self) -> None:
        """Explicitly clear a latched stop without starting robot motion."""
        with self._lock:
            if self._controller is not None:
                phase = self.status().get("phase")
                if phase == "fault":
                    raise RuntimeError("fault 状态不能复位；请 close() 后创建新实例")
            self._stop_latched = False
            self._stop_reason = None

    def status(self) -> dict[str, object]:
        """Return JSON-safe controller and interface state."""
        with self._lock:
            if self._controller is None:
                payload: dict[str, object] = {
                    "phase": "created",
                    "message": "控制器尚未启动",
                    "running": False,
                    "error": None,
                }
            else:
                payload = _status_to_dict(self._controller.get_status())
            payload.update(
                stop_latched=self._stop_latched,
                stop_reason=self._stop_reason,
                policy_settled=self._settled,
                lateral_supported=False,
            )
            return payload

    def close(self) -> None:
        """Hold zero briefly, then release LowCmd into passive damping."""
        with self._lock:
            controller = self._controller
            if controller is None:
                return
            if controller.is_running:
                deadline = time.monotonic() + self.config.close_zero_hold_seconds
                while time.monotonic() < deadline and controller.is_running:
                    controller.stop_motion()
                    time.sleep(min(0.05, max(0.0, deadline - time.monotonic())))
            controller.shutdown()
            self._settled = False

    def __enter__(self) -> "Go2LocomotionInterface":
        self.start()
        return self

    def __exit__(self, exc_type: Any, exc: Any, traceback: Any) -> None:
        self.close()


def create_go2_controller(config: Go2ControlConfig) -> Go2LocomotionInterface:
    """Create a controller without connecting to or commanding the robot."""
    return Go2LocomotionInterface(config)


__all__ = [
    "Go2ControlConfig",
    "Go2LocomotionInterface",
    "create_go2_controller",
]

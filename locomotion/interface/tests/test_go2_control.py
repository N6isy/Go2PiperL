from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import unittest
from unittest.mock import patch

from locomotion.interface.go2_control import (
    Go2ControlConfig,
    create_go2_controller,
)


class _Phase(str, Enum):
    RUNNING = "running"
    STOPPED = "stopped"


@dataclass
class _Status:
    phase: _Phase
    message: str
    running: bool
    error: str | None = None


@dataclass
class _Command:
    requested_vx: float
    requested_wz: float
    applied_vx: float
    applied_wz: float
    clipped: bool


class _FakeRuntimeController:
    def __init__(self) -> None:
        self.is_running = False
        self.start_calls = 0
        self.commands: list[tuple[float, float]] = []
        self.shutdown_calls = 0

    def start(self) -> _Status:
        self.start_calls += 1
        self.is_running = True
        return self.get_status()

    def stop_motion(self) -> _Command:
        return self.set_velocity(0.0, 0.0)

    def set_velocity(self, vx: float, wz: float) -> _Command:
        self.commands.append((vx, wz))
        return _Command(vx, wz, vx, wz, False)

    def get_status(self) -> _Status:
        phase = _Phase.RUNNING if self.is_running else _Phase.STOPPED
        return _Status(phase, "fake", self.is_running)

    def shutdown(self) -> None:
        self.shutdown_calls += 1
        self.is_running = False


class Go2ControlTests(unittest.TestCase):
    def setUp(self) -> None:
        self.fake = _FakeRuntimeController()
        self.config = Go2ControlConfig(
            network_interface="test0",
            safety_confirmed=True,
            policy_settle_seconds=0.0,
            close_zero_hold_seconds=0.0,
        )

    def test_first_velocity_starts_once_and_forwards_vx_wz(self) -> None:
        with patch(
            "locomotion.interface.go2_control._build_runtime_controller",
            return_value=self.fake,
        ):
            controller = create_go2_controller(self.config)
            result = controller.send_velocity(0.2, 0.0, -0.1)
            controller.send_velocity(0.1, 0.0, 0.2)

        self.assertEqual(self.fake.start_calls, 1)
        self.assertEqual(self.fake.commands[-2:], [(0.2, -0.1), (0.1, 0.2)])
        self.assertEqual(result["applied_vx_mps"], 0.2)

    def test_nonzero_lateral_command_is_rejected_before_start(self) -> None:
        with patch(
            "locomotion.interface.go2_control._build_runtime_controller",
            return_value=self.fake,
        ):
            controller = create_go2_controller(self.config)
            with self.assertRaisesRegex(ValueError, "不支持横移"):
                controller.send_velocity(0.0, 0.1, 0.0)

        self.assertEqual(self.fake.start_calls, 0)

    def test_stop_is_latched_until_explicit_reset(self) -> None:
        with patch(
            "locomotion.interface.go2_control._build_runtime_controller",
            return_value=self.fake,
        ):
            controller = create_go2_controller(self.config)
            controller.send_velocity(0.2, 0.0, 0.0)
            controller.stop("navigation_timeout")
            with self.assertRaisesRegex(RuntimeError, "停止已锁存"):
                controller.send_velocity(0.1, 0.0, 0.0)
            self.assertTrue(controller.status()["stop_latched"])
            controller.reset_stop()
            controller.send_velocity(0.1, 0.0, 0.0)

        self.assertEqual(self.fake.commands[-1], (0.1, 0.0))

    def test_close_releases_runtime(self) -> None:
        with patch(
            "locomotion.interface.go2_control._build_runtime_controller",
            return_value=self.fake,
        ):
            controller = create_go2_controller(self.config)
            controller.start()
            controller.close()

        self.assertEqual(self.fake.shutdown_calls, 1)
        self.assertFalse(controller.status()["policy_settled"])


if __name__ == "__main__":
    unittest.main()

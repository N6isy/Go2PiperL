"""Offline hold regression. No physical robot or CAN transport."""

import math
from types import SimpleNamespace

import pytest

from piper_l_task.bench_tabletop_hover import BenchTabletopHover
from piper_l_task import trajectory_stream


START = (
    1.8142173975705458,
    1.5074932348250623,
    -1.0149962264973025,
    0.005393067388662479,
    1.2175242328987244,
    0.19821704314899602,
)

MOTORS = (
    1.815, 1.491, -1.023,
    0.005, 1.218, 0.196,
)


class FakePort:
    def set_speed_percent(self, *args):
        pass

    def set_motion_mode(self, *args):
        pass


class FakeFeedback:
    def __init__(self, motor_shift=0.0, recover=True):
        self.t = 0.0
        self.motor_shift = motor_shift
        self.recover = recover

    def clock(self):
        return self.t

    def sleep(self, seconds):
        self.t += seconds

    def emit(self, *args):
        pass

    def read(self, phase):
        joints = list(START)
        motors = list(MOTORS)

        # Initially valid, then J4 controller snaps to zero.
        if self.t >= 0.10:
            joints[3] = 0.0

        # During hover_hold, optionally recover the nonzero report.
        if self.t >= 0.85:
            if self.recover:
                joints[3] = START[3]
            motors[3] += self.motor_shift

        return SimpleNamespace(
            joints=tuple(joints),
            motors=tuple(motors),
            velocities=(0.0,) * 6,
            enabled=(True,) * 6,
            ctrl_mode=1,
            motion_mode=1,
            arm_status=0,
            teach_status=0,
            driver_fault=False,
            joint_fault=False,
            source_times=tuple(
                1000.0 + self.t + i * 0.000001
                for i in range(16)
            ),
        )


def simulate(monkeypatch, motor_shift=0.0, recover=True):
    io = FakeFeedback(motor_shift, recover)

    def fake_follow(controller, start, goals, state,
                    *, target_then_mode):
        # Explicitly skip all movement commands.
        return state

    monkeypatch.setattr(
        trajectory_stream,
        "follow",
        fake_follow,
    )

    arm = BenchTabletopHover(
        FakePort(),
        io.read,
        clock=io.clock,
        sleep=io.sleep,
        emit=io.emit,
        speed_percent=5,
    )

    # No live SDK or real speed feedback.
    arm.check_speed = lambda state, **kwargs: True

    plan = {
        "kind": "TABLETOP_NO_CONTACT_HOVER",
        "units": "m_rad",
        "gripper_operation": False,
        "execution_mode": "timed_stream",
        "speed_percent": 5,
        "start_joints_rad": list(START),
        "command_joints_rad": [list(START)],
        "goal_joints_rad": list(START),
    }

    result = arm.hover(plan)
    return io, result


def test_j4_zero_report_recovery_does_not_break_hold(monkeypatch):
    io, state = simulate(
        monkeypatch,
        motor_shift=0.0,
        recover=True,
    )

    assert io.t >= 1.0
    assert state.joints[3] == START[3]
    assert state.motors[3] == MOTORS[3]


def test_j4_real_motor_drift_still_breaks_hold(monkeypatch):
    with pytest.raises(
        RuntimeError,
        match="hover holding feedback failed",
    ):
        simulate(
            monkeypatch,
            motor_shift=0.006,
            recover=False,
        )

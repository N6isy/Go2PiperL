"""Offline regression for PiPER-L hover preflight near-zero feedback.

No CAN transport, SDK instance, robot commands, or physical motion.
"""
import ast
import math
import textwrap
from pathlib import Path
from types import SimpleNamespace

import pytest

from piper_l_task import bench_tabletop_hover as hover
from piper_l_task.bench_j1_turn import BenchJ1Turn


# Real round_0 start, from 20261113_133421_783045.
START = (
    1.8142173975705458,
    1.5074932348250623,
    -1.0149962264973025,
    0.005393067388662479,
    1.2175242328987244,
    0.19821704314899602,
)

MOTORS = (
    1.815,
    1.491,
    -1.023,
    0.005,
    1.218,
    0.196,
)


def changed(values, index, value):
    result = list(values)
    result[index] = value
    return tuple(result)


def make_state(t, joints=START, motors=MOTORS, frozen=False):
    # Synthetic fresh timestamps. No real clock or CAN access.
    stamp = 1000.0 if frozen else 1000.0 + t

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
        source_times=tuple(stamp + i * 0.000001 for i in range(16)),
    )


def actual_ready():
    """Extract the actual nested ready() predicate from project source.

    This tests the current implementation rather than a rewritten formula.
    Only the predicate is executed; no surrounding hardware code runs.
    """
    path = Path(hover.__file__)
    source = path.read_text(encoding="utf-8")
    tree = ast.parse(source)

    matches = [
        node
        for node in ast.walk(tree)
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef))
        and node.name == "ready"
        and "actual arm differs from reviewed hover start"
        in (ast.get_source_segment(source, node) or "")
    ]

    assert len(matches) == 1, (
        "无法唯一定位 hover_preflight 的 ready()，"
        "请检查 bench_tabletop_hover.py"
    )

    ready_source = textwrap.dedent(
        ast.get_source_segment(source, matches[0])
    )

    factory_source = (
        "def factory(start):\n"
        "    preflight_anchor = None\n"
        "    preflight_reference = None\n"
        + textwrap.indent(ready_source, "    ")
        + "\n    return ready\n"
    )

    namespace = {
        "math": math,
        "NearZeroReference": hover.NearZeroReference,
    }
    exec(compile(factory_source, str(path), "exec"), namespace)

    return namespace["factory"](START)


class FakeIO:
    """Read-only synthetic feedback source for the real wait() method."""

    def __init__(self, waveform):
        self.t = 0.0
        self.phase = "hover_preflight"
        self.waveform = waveform
        self.read_count = 0

    def clock(self):
        return self.t

    def sleep(self, seconds):
        self.t += seconds

    def read(self, phase):
        self.read_count += 1
        return self.waveform(self.t)

    def check_health(self, state):
        assert all(state.enabled)
        assert not state.driver_fault
        assert not state.joint_fault

    def check_speed(self, state):
        return True

    def emit(self, phase, state):
        pass


def simulate(waveform, timeout=1.5):
    io = FakeIO(waveform)
    ready = actual_ready()

    result = BenchJ1Turn.wait(
        io,
        ready,
        timeout=timeout,
        dwell=0.3,
    )

    return io, result


def test_01_stable_start_accepted():
    io, result = simulate(lambda t: make_state(t))
    assert result is not None
    assert io.t >= 0.3


def test_02_j4_zero_report_motor_stable_accepted():
    def waveform(t):
        joints = START
        if t >= 0.10:
            joints = changed(START, 3, 0.0)
        return make_state(t, joints=joints)

    io, result = simulate(waveform)

    assert result is not None
    assert io.t >= 0.3
    assert result.joints[3] == 0.0
    assert result.motors[3] == 0.005


def test_03_initial_start_mismatch_rejected():
    wrong = changed(
        START,
        1,
        START[1] + math.radians(0.2),
    )

    with pytest.raises(ValueError, match="hover start"):
        simulate(lambda t: make_state(t, joints=wrong))


def test_04_other_joint_drift_rejected():
    def waveform(t):
        joints = START
        if t >= 0.10:
            joints = changed(
                START,
                1,
                START[1] + math.radians(0.2),
            )
        return make_state(t, joints=joints)

    with pytest.raises(ValueError, match="hover start"):
        simulate(waveform)


def test_05_j4_real_motor_delta_rejected():
    def waveform(t):
        joints = START
        motors = MOTORS

        if t >= 0.10:
            joints = changed(START, 3, 0.0)
            motors = changed(MOTORS, 3, MOTORS[3] + 0.004)

        return make_state(t, joints=joints, motors=motors)

    with pytest.raises(ValueError):
        simulate(waveform)


def test_06_stale_feedback_rejected():
    with pytest.raises(TimeoutError):
        simulate(
            lambda t: make_state(t, frozen=True),
            timeout=0.8,
        )

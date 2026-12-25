import json
import math
from pathlib import Path

import pytest

from test_tabletop_hover import fixture
from piper_l_task.bench_failure import TrackingDeviation


PLAN_PATH = Path(
    "output/desktop_run_20261112_163439_365833/side_view.json"
)


def make_simulation():
    # Load the original collision-checked trajectory.
    plan = json.loads(PLAN_PATH.read_text())

    # Construct an in-memory robot simulator.
    rig, policy, _ = fixture()

    # Match the original trajectory start position.
    rig.q = rig.m = tuple(plan["start_joints_rad"])

    # Match the original 5% speed profile.
    policy.speed_percent = 5

    def set_speed(value):
        assert value == 5

    rig.set_speed_percent = set_speed

    return rig, policy, plan


def test_real_side_transition_without_false_stall():
    rig, policy, plan = make_simulation()

    # Run the original 177-point path in simulation.
    policy.hover(plan)

    assert rig.q == pytest.approx(
        plan["goal_joints_rad"],
        abs=math.radians(0.15)
    )


def test_real_side_transition_with_frozen_j2():
    rig, policy, plan = make_simulation()

    original_sleep = policy.sleep
    frozen_j2 = rig.q[1]

    def sleep_with_frozen_j2(dt):
        original_sleep(dt)

        # Simulate J2 being stuck while the other
        # joints can still respond to commands.
        q = list(rig.q)
        m = list(rig.m)

        q[1] = frozen_j2
        m[1] = frozen_j2

        rig.q = tuple(q)
        rig.m = tuple(m)

    policy.sleep = sleep_with_frozen_j2

    # The monitoring system must reject this fault.
    with pytest.raises(TrackingDeviation):
        policy.hover(plan)

    assert len(rig.targets) > 0

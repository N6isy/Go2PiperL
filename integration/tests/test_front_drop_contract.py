from __future__ import annotations

import math
from types import SimpleNamespace

from d1_drop_action_worker import fixed_front_plan_error


def plan(orientation, candidates=1, frame="base_link"):
    return SimpleNamespace(
        candidates_evaluated=candidates,
        release_pose=SimpleNamespace(
            header=SimpleNamespace(frame_id=frame),
            pose=SimpleNamespace(orientation=orientation),
        ),
    )


def quaternion(x=0.0, y=0.0, z=0.0, w=1.0):
    return SimpleNamespace(x=x, y=y, z=z, w=w)


def test_fixed_front_plan_accepts_one_forward_candidate():
    half = math.sqrt(0.5)
    assert fixed_front_plan_error(plan(quaternion(y=half, w=half)), "base_link") is None


def test_fixed_front_plan_rejects_legacy_downward_or_multiple_candidates():
    assert fixed_front_plan_error(plan(quaternion()), "base_link") is not None
    half = math.sqrt(0.5)
    assert fixed_front_plan_error(
        plan(quaternion(y=half, w=half), candidates=2), "base_link"
    ) is not None
    assert fixed_front_plan_error(
        plan(quaternion(y=half, w=half), frame="map"), "base_link"
    ) is not None

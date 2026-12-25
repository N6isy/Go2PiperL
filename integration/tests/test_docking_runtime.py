import math
from integration.docking_runtime import valid_runtime, within_runtime


def test_unlimited_docking_does_not_expire_while_adjusting():
    assert valid_runtime(0)
    assert within_runtime(3600, 0)


def test_explicit_finite_limit_still_works():
    assert valid_runtime(60)
    assert within_runtime(60, 60)
    assert not within_runtime(60.1, 60)


def test_invalid_limits_rejected():
    for value in (-1, 1, 121, math.inf, math.nan):
        assert not valid_runtime(value)

import pytest

from integration.pickup_watch_policy import (
    MISSION_CLASSES,
    first_verified_mission_class,
    has_pickup_target,
)


def test_requires_depth_verified_target_class():
    item = {
        "class_name": "yellow_cube", "accepted": True,
        "status": "depth_verified", "confidence": 0.91, "distance_m": 0.82,
    }
    assert has_pickup_target([item], "yellow_cube")
    assert not has_pickup_target([item], "bowl")
    assert not has_pickup_target([{**item, "status": "rgb_only_unverified"}], "yellow_cube")
    assert not has_pickup_target([{**item, "distance_m": float("nan")}], "yellow_cube")
    assert not has_pickup_target([{**item, "confidence": 0.69}], "yellow_cube")


def test_first_verified_class_ignores_completed_and_unverified():
    cube = {"class_name": "yellow_cube", "accepted": True,
            "status": "depth_verified", "confidence": 0.91, "distance_m": 0.82}
    bowl = {**cube, "class_name": "bowl", "distance_m": 0.74}
    zucchini = {**cube, "class_name": "zucchini", "distance_m": 0.60,
                "status": "rgb_only_unverified"}
    assert first_verified_mission_class([cube, bowl, zucchini], MISSION_CLASSES) == "bowl"
    assert first_verified_mission_class([cube, bowl], frozenset({"yellow_cube"})) == "yellow_cube"
    assert first_verified_mission_class([cube], frozenset({"zucchini"})) is None


def test_first_verified_class_rejects_unknown_mission_class():
    with pytest.raises(ValueError, match="unknown mission class"):
        first_verified_mission_class([], frozenset({"other"}))

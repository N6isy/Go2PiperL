from diagnose_avoidance_sport_move import diagnostic_speed, has_directional_progress


def test_probe_is_bounded_and_directional():
    assert diagnostic_speed(False) == 0.10
    assert diagnostic_speed(True) == -0.10
    assert has_directional_progress(0.03, False)
    assert not has_directional_progress(-0.03, False)
    assert has_directional_progress(-0.03, True)
    assert not has_directional_progress(0.03, True)

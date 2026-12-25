from docking_feedback_guard import feedback_fault


def test_blocking_camera_read_stops_independently_of_main_loop():
    assert feedback_fault(True, 1.01, True) is not None
    assert feedback_fault(True, .4, True) is None


def test_reverse_requires_fresh_rear_but_idle_does_not():
    assert feedback_fault(True, .1, True, True, None) is not None
    assert feedback_fault(True, .1, True, True, 5.) is None
    assert feedback_fault(False, 20., False, True, None) is None

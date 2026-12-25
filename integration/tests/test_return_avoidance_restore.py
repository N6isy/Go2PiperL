from manage_return_obstacle_avoidance import restore_after_stop


class FakeProbe:
    def __init__(self, sets, reads):
        self.sets = iter(sets)
        self.reads = iter(reads)
        self.set_count = 0
        self.read_count = 0

    def set_enabled(self, enabled):
        assert enabled is True
        self.set_count += 1
        result = next(self.sets)
        if isinstance(result, Exception):
            raise result

    def get_enabled(self):
        self.read_count += 1
        result = next(self.reads)
        if isinstance(result, Exception):
            raise result
        return result


def test_restore_accepts_applied_but_timed_out_setter():
    probe = FakeProbe([RuntimeError("timeout")], [True])
    restore_after_stop(probe)
    assert (probe.set_count, probe.read_count) == (1, 1)


def test_restore_retries_only_after_off_readback():
    probe = FakeProbe([RuntimeError("timeout"), None], [False])
    restore_after_stop(probe)
    assert (probe.set_count, probe.read_count) == (2, 1)


def test_restore_does_not_repeat_setter_without_readback():
    probe = FakeProbe([RuntimeError("timeout")], [RuntimeError("read timeout")])
    try:
        restore_after_stop(probe)
    except RuntimeError as error:
        assert "unverified" in str(error)
    else:
        raise AssertionError("unverified restoration must fail closed")
    assert (probe.set_count, probe.read_count) == (1, 1)

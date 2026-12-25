from piper_l_task import feedback_capture


def test_frame_queued_during_socket_creation_is_not_mistaken_for_pre_capture(monkeypatch):
    monkeypatch.setattr(feedback_capture.time,'time',lambda:1000.)
    monkeypatch.setattr(feedback_capture.time,'monotonic',lambda:10.)
    def factory(**kwargs):
        return dict(kernel_wall=1000.0001,now_mono=10.0004,now_wall=1000.0004)
    queued,store=feedback_capture.open_feedback_capture(factory,channel='can0')
    store.ingest(0x255,b'\0'*8,**queued)
    assert store.fault is None
    assert 0x255 in store.view(10.0004)[0]


def test_actually_stale_queued_frame_still_faults(monkeypatch):
    monkeypatch.setattr(feedback_capture.time,'time',lambda:1000.)
    monkeypatch.setattr(feedback_capture.time,'monotonic',lambda:10.)
    _,store=feedback_capture.open_feedback_capture(lambda:None)
    store.ingest(0x255,b'\0'*8,kernel_wall=1000.001,now_mono=10.5,now_wall=1000.5)
    assert store.fault is not None


def test_clock_pair_measures_midpoint_and_sampling_uncertainty(monkeypatch):
    stamps=iter([10.,10.000004])
    monkeypatch.setattr(feedback_capture.time,'monotonic',lambda:next(stamps))
    monkeypatch.setattr(feedback_capture.time,'time',lambda:1000.)
    wall,mono,error=feedback_capture.clock_pair()
    assert wall==1000.
    assert abs(mono-10.000002)<1e-10 and abs(error-.000002)<1e-10


def test_small_mapping_future_requires_measured_uncertainty_and_real_wall_age():
    from piper_l_task.feedback import FeedbackStore
    s=FeedbackStore(started_mono=10.,started_wall=1000.,clock_uncertainty_s=.00001)
    s.ingest(0x255,b'\0'*8,kernel_wall=1000.1,now_mono=10.099995,now_wall=1000.100005)
    assert s.fault is None
    assert s.view(10.099995)[0][0x255].timestamp==10.099995
    s.ingest(0x255,b'\0'*8,kernel_wall=1000.1001,now_mono=10.10001,now_wall=1000.100015)
    assert s.fault is not None  # actual future wall time still rejected

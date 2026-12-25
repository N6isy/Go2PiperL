import math
from pathlib import Path
import pytest
from integration.wait_front_rgbd_ready import front_ready


def ready():
    return dict(service='go2_task_dashboard',read_only=True,front_age_s=.2,front_fps=5.,
                front_recent_frames=12,front_recent_span_s=2.5,front_max_gap_s=.4,errors={})


def test_live_frames_are_required_not_merely_a_listening_service():
    assert front_ready(ready())
    assert not front_ready(dict(service='go2_task_dashboard',read_only=True))


@pytest.mark.parametrize('key,value',[('front_age_s',None),('front_age_s',2.),
    ('front_age_s',math.nan),('front_fps',0.),('front_fps',math.inf),('read_only',False)])
def test_missing_stale_or_invalid_frames_are_rejected(key,value):
    status=ready(); status[key]=value
    assert not front_ready(status)


@pytest.mark.parametrize('key,value',[('front_recent_frames',1),('front_recent_span_s',.5),
                                    ('front_max_gap_s',1.1),('front_fps',1.5)])
def test_single_burst_or_intermittent_frames_do_not_pass(key,value):
    status=ready(); status[key]=value
    assert not front_ready(status)


def test_upstream_error_blocks_camera_readiness():
    status=ready(); status['errors']={'front':'upstream closed'}
    assert not front_ready(status)


def test_gate_precedes_discovery_and_motion_pipeline_start():
    source=(Path(__file__).resolve().parents[1]/'run_integrated_real_task.sh').read_text()
    camera=source.index('start-camera --confirm CAMERA_ONLY')
    gate=source.index('wait_front_rgbd_ready.py')
    discovery=source.index('if [[ "$run_mode" == "discover" ]]; then',gate)
    assert camera<gate<discovery

from types import SimpleNamespace as NS
from unittest.mock import Mock
import json
import sys
import pytest
import manage_return_obstacle_avoidance as module
from diagnose_avoidance_sport_move import Probe as RealProbe


def test_freeavoid_reuses_node_and_only_sends_mode_request(monkeypatch):
    monkeypatch.setattr(module.rclpy, 'spin_once', lambda *a, **k: None)
    node=NS(publisher=NS(get_subscription_count=lambda: 1), publish_request=Mock())
    module.request_freeavoid_off(node)
    assert node.publish_request.call_count == 3
    assert all(call.args == (2048, {'data': False}) for call in node.publish_request.call_args_list)


def test_missing_sport_reader_sends_nothing(monkeypatch):
    clock=[0.]
    monkeypatch.setattr(module.time, 'monotonic', lambda: clock[0])
    monkeypatch.setattr(module.rclpy, 'spin_once', lambda *a, **k: clock.__setitem__(0,clock[0]+.05))
    node=NS(publisher=NS(get_subscription_count=lambda: 0), publish_request=Mock())
    with pytest.raises(RuntimeError, match='Sport subscriber unavailable'):
        module.request_freeavoid_off(node, .2)
    node.publish_request.assert_not_called()


def test_navigation_launchers_no_fixed_startup_sleep_and_keep_shutdown_guards():
    from pathlib import Path
    root=Path(__file__).parents[1]
    for name in ('run_integrated_real_task.sh','run_commissioning_return_only.sh'):
        source=(root/name).read_text()
        assert 'sleep 3' not in source
        assert 'prepare-disable ATTENDED_RETURN_AVOIDANCE_OFF' in source
        assert 'stop-and-restore RESTORE_AVOIDANCE_AND_STOP' in source
    source=(root/'run_commissioning_return_only.sh').read_text()
    assert 'handoff STOP_BEFORE_VISUAL_HANDOFF' in source
    assert source.index('check_nav_ready_without_motion |') < source.index('manage_independent_avoidance prepare-disable')
    assert source.index('stop_group "$navigation_pid"', source.index('nav_result=$?')) < source.index('manage_independent_avoidance handoff')
    entry=(root/'run_integrated_real_task.sh').read_text()
    section=entry[entry.index('start_commissioning_patrol_after_empty_demo() {'):]
    assert section.index('check_patrol_ready_without_motion >>') < section.index('manage_independent_avoidance prepare-disable')
    import yaml
    config=yaml.safe_load((root/'config/drop_return_navigation.yaml').read_text())
    assert config['go2_exploration_safety']['ros__parameters']['request_avoidance_on_start'] is False


@pytest.mark.parametrize('setter_timeout', [False, True])
def test_combined_prepare_retains_readback_and_timeout_restore(monkeypatch, setter_timeout):
    class Fake:
        def __init__(self):
            self.enabled=True; self.calls=[]; self.stops=0
            self.latest_state=NS(mode=1)
            self.publisher=NS(get_subscription_count=lambda: 1)
        def wait_service_ready(self): pass
        def feedback_ok(self): return True
        def publish_request(self, api_id, payload): self.calls.append(('sport',api_id,payload))
        def rpc(self, api_id, payload):
            self.calls.append(('avoid',api_id,payload))
            if api_id==1002:return json.dumps({'enable':self.enabled})
            self.enabled=payload['enable']
            if setter_timeout and not self.enabled:raise RuntimeError('reply timeout after applied OFF')
            return '{}'
        def get_enabled(self): return RealProbe.get_enabled(self)
        def set_enabled(self,value): return RealProbe.set_enabled(self,value)
        def stop(self): self.stops+=1
        def destroy_node(self): pass
    node=Fake()
    monkeypatch.setattr(module,'Probe',lambda:node)
    monkeypatch.setattr(sys,'argv',['guard','prepare-disable','--confirm','ATTENDED_RETURN_AVOIDANCE_OFF'])
    monkeypatch.setattr(module.rclpy,'init',lambda:None)
    monkeypatch.setattr(module.rclpy,'shutdown',lambda:None)
    monkeypatch.setattr(module.rclpy,'ok',lambda:True)
    monkeypatch.setattr(module.rclpy,'spin_once',lambda *a,**k:None)
    result=module.main()
    assert [c for c in node.calls if c[0]=='sport']==[('sport',2048,{'data':False})]*3
    if setter_timeout:
        assert result==2 and node.enabled is True and node.stops==1
        assert node.calls[-2:]==[('avoid',1001,{'enable':True}),('avoid',1002,{})]
    else:
        assert result==0 and node.enabled is False
        assert node.calls[-2:]==[('avoid',1001,{'enable':False}),('avoid',1002,{})]

import ast
import json
from pathlib import Path
import pytest
from piper_l_task.execution_handoff import prepare
from piper_l_task.watchdog import DeadlineWatchdog


@pytest.mark.parametrize('stage,module',[('protected-carry-return','carry_session'),('protected-first-grasp','first_contact_session')])
def test_slow_proof_consumption_precedes_live_deadline(monkeypatch,tmp_path,stage,module):
    import importlib
    t=[10.];events=[];calls=[]
    path=tmp_path/'session.json';path.write_text(json.dumps(dict(supervised_carry_return_session=dict(automatic_contact=True))))
    def consume(p):calls.append(p);t[0]+=.7
    monkeypatch.setattr(importlib.import_module('piper_l_task.'+module),'consume',consume)
    grant=prepare(stage,path,emit=lambda phase,data:events.append((phase,data)),clock=lambda:t[0])
    watchdog=DeadlineWatchdog(started=t[0],heartbeat_timeout=.5,call_timeout=.5)
    watchdog.heartbeat(t[0]+.01)
    assert watchdog.fault is None and calls==[path]
    assert events[-1][1]['duration_s']==pytest.approx(.7)
    assert events[-1][1]['fresh_live_preflight_required']
    if module=='carry_session':assert grant['automatic_contact']
    # Once armed, real control stalls must still latch permanently.
    assert watchdog.poll(t[0]+.6)=='control heartbeat timeout'


def test_bad_evidence_aborts_handoff_before_control(monkeypatch,tmp_path):
    from piper_l_task import carry_session
    path=tmp_path/'session.json';path.write_text('{}')
    def reject(_):raise ValueError('contact proof changed')
    monkeypatch.setattr(carry_session,'consume',reject)
    with pytest.raises(ValueError,match='contact proof changed'):
        prepare('protected-carry-return',path,emit=lambda *a:None)


def test_actual_executor_orders_handoff_before_watchdog_and_live_cycle():
    # Safety ordering across the real CLI boundary, without importing its SDK.
    source=(Path(__file__).parents[1]/'tools/run_bench_home.py').read_text()
    tree=ast.parse(source)
    calls=[n for n in ast.walk(tree)if isinstance(n,ast.Call)]
    line=lambda name:min(n.lineno for n in calls if isinstance(n.func,ast.Name)and n.func.id==name)
    assert line('prepare_waypoints')<line('open_feedback_capture')
    assert line('prepare_handoff')<line('DeadlineWatchdog')
    cycle=min(n.lineno for n in calls if isinstance(n.func,ast.Attribute)and n.func.attr=='run_cycle')
    assert line('DeadlineWatchdog')<cycle

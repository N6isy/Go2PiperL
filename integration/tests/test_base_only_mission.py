import ast
import subprocess
from pathlib import Path
from types import SimpleNamespace as NS

import pytest
from integration.three_object_mission import MissionLedger, atomic_json, run_mission

ROOT = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize('base_only', [True, False])
def test_pickup_watch_preserves_patrol_entry_mode_arguments(base_only):
    source=(ROOT/'run_integrated_real_task.sh').read_text()
    begin=source.index('start_commissioning_patrol_after_empty_demo() {')
    end=source.index('\n}',begin)
    lines=source[begin:end].splitlines()
    mode_line=next(line for line in lines if 'entry_args+=(--base-only-fixed-arm)' in line)
    watch_line=next(line for line in lines if 'entry_args' in line and '--pickup-watch-result' in line)
    script='\n'.join([
        'base_only_fixed_arm='+('true' if base_only else 'false'),
        'entry_watch_file=/tmp/test_target.json', 'entry_args=()',
        mode_line,watch_line, 'printf "%s\\n" "${entry_args[@]}"'])
    result=subprocess.run(['bash','-c',script],capture_output=True,text=True,check=True)
    expected=(['--base-only-fixed-arm'] if base_only else [])+[
        '--pickup-watch-result','/tmp/test_target.json']
    assert result.stdout.splitlines()==expected

def base_result(name):
    return dict(class_name=name, pickup_outcome='skipped_fixed_arm', return_complete=True,
                dock_complete=True, drop_simulated=True, fixed_arm_secured=True,
                arm_commands_sent=False)

def test_three_base_cycles_use_only_explicit_no_arm_branches(tmp_path):
    class Fake:
        directory = ROOT
        output = tmp_path
        calls = []
        names = iter(['bowl', 'zucchini', 'yellow_cube'])
        def ensure_localization(self): pass
        def cleanup(self): pass
        def run(self, args):
            self.calls.append(args)
            assert '--base-only-fixed-arm' in args
            if '--discover-mission-target' in args:
                atomic_json(Path(args[args.index('--watch-result-file')+1]),
                            dict(class_name=next(self.names), motion_output=False, confirmed_frames=3))
            else:
                atomic_json(Path(args[args.index('--result-file')+1]),
                            base_result(args[args.index('--target-class')+1]))
    ledger=MissionLedger(tmp_path/'state.json', base_only=True)
    fake=Fake()
    run_mission(fake,ledger)
    assert ledger.state['completed']==['bowl','zucchini','yellow_cube']
    assert ledger.state['mode']=='base_only_fixed_arm'
    assert all(c['arm_commands_sent'] is False for c in ledger.state['cycles'])
    assert ledger.state['final_stop']=='basket'

@pytest.mark.parametrize('key,value', [('dock_complete',False),('arm_commands_sent',True),
                                      ('drop_simulated',False),('pickup_outcome','held')])
def test_base_mode_cannot_claim_real_grasp_or_incomplete_return(tmp_path,key,value):
    ledger=MissionLedger(tmp_path/'state.json',True); ledger.select('bowl')
    result=base_result('bowl'); result[key]=value
    with pytest.raises(ValueError): ledger.complete(result)

def test_normal_ledger_rejects_base_simulation(tmp_path):
    ledger=MissionLedger(tmp_path/'state.json'); ledger.select('bowl')
    with pytest.raises(ValueError): ledger.complete(base_result('bowl'))

def test_lying_hold_waits_five_seconds_after_transition_without_arm_call():
    tree=ast.parse((ROOT/'go2_sport_task_gateway.py').read_text())
    method=next(n for n in ast.walk(tree) if isinstance(n,ast.FunctionDef) and n.name=='_advance_task')
    scope={'STANDUP_API_ID':1004}
    exec(compile(ast.Module(body=[method],type_ignores=[]),'<gateway>','exec'),scope)
    emitted=[]
    node=NS(task_phase='lying_down',task_phase_started=0.,
            args=NS(base_only_fixed_arm=True,lying_hold_seconds=5.,lie_transition_time=2.,
                    commissioning_skip_arm_pick=True),
            _publish_posture=emitted.append,get_logger=lambda:NS(error=lambda *a:None))
    scope['_advance_task'](node,6.99)
    assert not emitted and node.task_phase=='lying_down'
    scope['_advance_task'](node,7.0)
    assert emitted==[1004] and node.task_phase=='standing'

def test_drop_worker_is_not_in_base_branch():
    source=(ROOT/'run_integrated_real_task.sh').read_text()
    begin=source.index('if [[ $child_status -eq 0 && "$base_only_fixed_arm" == true ]]; then')
    end=source.index('elif [[ $child_status -eq 0 ]]; then',begin)
    assert 'BASE-ONLY DROP SIMULATED' in source[begin:end]
    assert 'd1_drop_action_worker' not in source[begin:end]

def test_patrol_entry_explicit_fixed_arm_gate():
    tree=ast.parse((ROOT/'return_payload_to_drop_zone.py').read_text())
    method=next(n for n in ast.walk(tree) if isinstance(n,ast.FunctionDef) and n.name=='required_arm_ready')
    scope={}; exec(compile(ast.Module(body=[method],type_ignores=[]),'<return>','exec'),scope)
    assert scope['required_arm_ready'](NS(base_only_fixed_arm=True)) is True

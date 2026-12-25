"""Backend routing is pure and cannot trigger a real control command."""
from pathlib import Path
import pytest
from piper_l_task.checked_sdk_routing import forward_checked_sdk_flag as flag


@pytest.mark.parametrize('tool',["run_d1_top_observation.py","resume_cube_no_contact.py","run_cube_finetune.py"])
def test_sdk_enabled_reaches_nested_no_contact(tool):
    assert flag(tool,['--execute'],True)==('--sdk-checked-waypoints',)
    assert flag(tool,['--execute'],False)==()


def test_sdk_reaches_hover_first_grasp_and_carry_held_stage():
    assert flag('run_bench_home.py',['--stage','tabletop-hover'],True)==('--sdk-checked-waypoints',)
    assert flag('run_bench_home.py',['--stage','protected-carry-return'],True)==('--sdk-checked-waypoints',)
    assert flag('run_bench_home.py',['--stage','protected-first-grasp'],True)==('--sdk-checked-waypoints',)
    for stage in ('tabletop-descent','tabletop-observe','cube-approach'):
        assert flag('run_bench_home.py',['--stage',stage],True)==()
    assert flag('run_bench_home.py',['--stage'],True)==()
    assert flag('run_bench_home.py',['--stage','tabletop-hover','--sdk-checked-waypoints'],True)==()


def test_unknown_scripts_never_receive_hardware_backend_override():
    for script in ('recover_home.py','analyze_tabletop.py','prepare_top_observation.py','run_empty_gripper_test.py'):
        assert flag(script,[],True)==()


def test_subprocess_layers_forward_flag_not_just_parse_it():
    root=Path(__file__).parents[1]
    paths=('run_desktop_task.py','run_d1_top_observation.py','resume_cube_no_contact.py','run_cube_finetune.py')
    for name in paths:
        s=(root/'tools'/name).read_text()
        assert 'forward_checked_sdk_flag(' in s, name
    for name in paths[1:]:
        assert "p.add_argument('--sdk-checked-waypoints'" in (root/'tools'/name).read_text()

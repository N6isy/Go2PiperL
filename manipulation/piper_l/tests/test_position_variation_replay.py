from pathlib import Path

from tools.replay_d1_cube_migration import replay


def test_recorded_pose_drives_new_viewpoints_and_ik_for_each_shift():
    root=Path(__file__).parents[1]
    # This is a math regression on retained evidence, not five physical trials.
    folder=root/'output/desktop_run_20261106_143624_679683/finetune/round_0/current'
    if not folder.exists():
        import pytest
        pytest.skip('local retained physical observation is not distributed')
    result=replay(folder)
    assert result['synthetic_target_offsets'] and result['recorded_replay']
    assert not result['hardware_execution_permitted'] and not result['collision_checked']
    assert len(result['scenarios'])==5
    for s in result['scenarios']:
        assert s['viewpoint_and_grasp_translate_correctly']
        assert s['status']=='DYNAMIC_IK_AND_VISUAL_CORRECTION_PASS'
        assert s['errors_m'][-1]<=.004
        assert s['stage_count']==9

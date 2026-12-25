import pytest

from piper_l_task.d1_perception import finetune_policy
from piper_l_task.piper_finetune_policy import effective_finetune_policy


@pytest.mark.parametrize('target', ['yellow_cube', 'zucchini', 'bowl'])
def test_shared_finetune_budget_preserves_class_specific_step(target):
    policy = effective_finetune_policy(target)
    original = finetune_policy(target)
    assert policy['max_total_m'] == pytest.approx(.035)
    assert policy['max_corrections'] == 8
    assert policy['gain'] == original['gain']
    assert policy['step_m'] == original['step_m']

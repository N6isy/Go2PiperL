from types import SimpleNamespace as S
from pathlib import Path
from piper_l_task.table_support import support_matrix,fixed_base_is_anchored
import pytest

def entry():return S(enabled=[])

def test_only_fixed_support_pair_is_added_and_prior_self_collisions_preserved():
    matrix=S(entry_names=['base_link','link1','wrist_camera_mount'],
        entry_values=[S(enabled=[False,True,False]),S(enabled=[True,False,False]),S(enabled=[False,False,False])],
        default_entry_names=['some_original_default'],default_entry_values=[False])
    changed=support_matrix(matrix,entry)
    assert matrix.entry_names==['base_link','link1','wrist_camera_mount']
    assert changed.default_entry_names==matrix.default_entry_names
    assert changed.default_entry_values==matrix.default_entry_values
    i=changed.entry_names.index('observed_table')
    assert [r.enabled[i] for r in changed.entry_values[:-1]]==[True,False,False]
    for row,original in zip(changed.entry_values,matrix.entry_values):
        assert row.enabled[:3]==original.enabled
    repeated=support_matrix(changed,entry)
    assert repeated.entry_names==changed.entry_names
    assert [r.enabled for r in repeated.entry_values]==[r.enabled for r in changed.entry_values]

def test_anchored_root_is_verified_and_moving_mount_is_rejected(tmp_path):
    p=tmp_path/'arm.urdf'
    p.write_text('<robot><joint type="revolute"><parent link="world"/><child link="base_link"/></joint></robot>')
    assert not fixed_base_is_anchored(p)
    assert fixed_base_is_anchored(Path(__file__).parents[1]/'vendor/piper_l_description.urdf')
    with pytest.raises(ValueError):support_matrix(S(entry_names=['a'],entry_values=[]),entry)


def test_go2_static_world_target_pair_only_exemption_preserves_every_moving_collision():
    m=S(entry_names=['base_link','link1','wrist_d435i_housing','gripper_link1'],
        entry_values=[S(enabled=[False,False,False,False]) for _ in range(4)])
    for target in ('no_contact_cube_envelope','no_contact_target'):
        out=support_matrix(m,entry,go2_body_fixed=True,static_scene_obstacles=(target,))
        names=out.entry_names
        def enabled(a,b):return out.entry_values[names.index(a)].enabled[names.index(b)]
        assert enabled('go2_stationary_body_envelope',target)
        assert enabled(target,'go2_stationary_body_envelope')
        for moving in ('link1','wrist_d435i_housing','gripper_link1'):
            assert enabled(moving,target) is False
            assert enabled(moving,'go2_stationary_body_envelope') is False
        assert not enabled('base_link',target)
        assert not enabled('link1','gripper_link1')
        assert (('no_contact_cube_envelope' in names) == (target=='no_contact_cube_envelope'))
        twice=support_matrix(out,entry,go2_body_fixed=True,static_scene_obstacles=(target,))
        assert [r.enabled for r in twice.entry_values]==[r.enabled for r in out.entry_values]


def test_static_pair_whitelist_requires_verified_fixed_go2():
    m=S(entry_names=[],entry_values=[])
    with pytest.raises(ValueError,match='fixed Go2'):
        support_matrix(m,entry,static_scene_obstacles=('no_contact_cube_envelope',))
    for bad in ('link1','wrist_d435i_housing','observed_table','held/yellow_cube'):
        with pytest.raises(ValueError,match='only named'):
            support_matrix(m,entry,go2_body_fixed=True,static_scene_obstacles=(bad,))
    with pytest.raises(ValueError,match='only named'):
        support_matrix(m,entry,go2_body_fixed=True,static_scene_obstacles=('no_contact_target','no_contact_target'))

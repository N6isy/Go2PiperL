import numpy as np
import pytest

from piper_l_task import direct_pregrasp
from piper_l_task.geometry import downward_pose


@pytest.mark.parametrize(('kind', 'height', 'error'), [
    ('yellow_cube', .100, .013),
    ('zucchini', .100, .021),
    ('bowl', .173, .014),
])
def test_full_correction_retains_contact_and_class_axis(monkeypatch, kind, height, error):
    tcp = downward_pose([error, 0, height], [0, 1, 0], [0, 0, 1])
    approach = downward_pose([0, 0, .08], [1, 0, 0], [0, 0, 1])
    grasp = approach.copy()
    grasp[2, 3] = -.012
    candidate = dict(index=0, pregrasp=approach.tolist(), grasp=grasp.tolist(), lift=approach.tolist())
    other = dict(candidate, index=1)
    report = dict(target_class=kind, object_geometry={'surface_center_m': [0, 0, 0]},
                  candidates=[candidate, other])
    monkeypatch.setattr(direct_pregrasp, 'body_from_report', lambda d: {'normal': [0, 0, 1]})

    def require_alignment(*_):
        raise ValueError('unaligned')

    monkeypatch.setattr(direct_pregrasp, 'parameters', require_alignment)
    proposal, aligned, measured = direct_pregrasp.target(report, tcp)
    assert not aligned
    assert measured == pytest.approx(error)
    expected_height = .08 if kind == 'bowl' else height
    for item in proposal['candidates']:
        assert np.asarray(item['pregrasp'])[:3, 3] == pytest.approx([0, 0, expected_height])
        assert np.asarray(item['grasp'])[:3, 3] == pytest.approx([0, 0, -.012])
    if kind == 'bowl':
        first, second = [np.array(item['pregrasp']) for item in proposal['candidates']]
        np.testing.assert_allclose(first[:3, :2], -second[:3, :2])
        np.testing.assert_allclose(first[:3, 2], second[:3, 2])
        assert [item['index'] for item in proposal['candidates']] == [0, 2]
    assert report['candidates'][0]['pregrasp'] == approach.tolist()

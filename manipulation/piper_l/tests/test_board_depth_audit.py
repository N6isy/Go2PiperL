import numpy as np
import pytest
from piper_l_task.board_depth_audit import compare_plane
from piper_l_task.board_depth_audit import require_unoccluded


@pytest.mark.parametrize('bias', [0., -.0055, .016])
def test_metric_plane_comparison_recovers_bias_without_applying_it(bias):
    k = dict(fx=900., fy=900., cx=20., cy=15.)
    plane = np.eye(4); plane[2, 3] = .27
    result = compare_plane(np.full((30, 40), .27+bias), np.ones((30, 40)), k, plane)
    assert result['z_difference_median_m'] == pytest.approx(bias)


def test_missing_depth_cannot_be_treated_as_agreement():
    plane = np.eye(4); plane[2, 3] = .27
    with pytest.raises(ValueError):
        compare_plane(np.zeros((30, 40)), np.ones((30, 40)),
                      dict(fx=900., fy=900., cx=20., cy=15.), plane)


def test_inside_image_is_insufficient_if_finger_occludes_board():
    finger = [[500, 510], [600, 510], [600, 720], [300, 720]]
    with pytest.raises(ValueError, match='occluded'):
        require_unoccluded([[550, 570]], [finger])
    require_unoccluded([[400, 300]], [finger])

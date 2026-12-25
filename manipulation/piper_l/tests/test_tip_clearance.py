import numpy as np
import pytest
from piper_l_task.tip_clearance import compare_height, stock_tip_clearance


def test_17mm_discrepancy_never_becomes_automatic_compensation():
    result = compare_height(.143, .160)
    assert result['status'] == 'HEIGHT_DISCREPANCY_BLOCKS_CONTACT'
    assert result['automatic_height_compensation_m'] == 0
    assert result['hardware_execution_permitted'] is False


def test_matching_ruler_is_not_motion_authorization():
    result = compare_height(.16, .162, ruler_uncertainty_m=.002)
    assert result['status'] == 'HEIGHT_CONSISTENT_REQUIRES_OTHER_PREFLIGHT'
    assert result['hardware_execution_permitted'] is False


def test_unknown_large_uncertainty_cannot_hide_discrepancy():
    with pytest.raises(ValueError):
        compare_height(.143, .160, ruler_uncertainty_m=.02)


def test_distal_cad_tip_not_finger_base_or_tcp_label():
    # Flange at300mm, approach down. Stock tip is at142.5mm from flange;
    # the CAD finger base is76.5mm behind it. Use the actual distal vertices.
    flange = np.diag([1., -1., -1., 1.])
    flange[2, 3] = .3
    heights = stock_tip_clearance(flange, .0946, [0., 0., 1.], 0.)
    assert heights == pytest.approx([.1575, .1575], abs=1e-6)

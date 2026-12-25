import numpy as np
import pytest
from piper_l_task.chessboard_geometry import geometry,load,object_points


def test_existing_gp100_geometry_and_order_remain_identical():
    b=geometry();assert b==dict(inner_columns=11,inner_rows=8,square_m=.006)
    pts=object_points();assert pts.shape==(88,3)
    np.testing.assert_array_equal(pts[:,:2],np.mgrid[0:11,0:8].T.reshape(-1,2)*.006)


def test_8x6_squares_gives35_inner_corners_with_measured_metric_spacing():
    b=load('config/chessboard_paper_8x6_34mm.json');assert b==dict(inner_columns=7,inner_rows=5,square_m=.034)
    pts=object_points(b);assert pts.shape==(35,3)
    np.testing.assert_allclose(pts[-1],[6*.034,4*.034,0.])
    assert np.linalg.norm(pts[1]-pts[0])==pytest.approx(.034)


@pytest.mark.parametrize('b',[
    dict(inner_columns=8,inner_rows=6,square_columns=8,square_rows=6,square_m=.034),
    dict(inner_columns=7,inner_rows=5,square_m=3.4),
    dict(inner_columns=7,inner_rows=5,square_m=float('nan')),
    dict(inner_columns=7,inner_rows=5,square_m=True),
])
def test_square_corner_confusion_and_wrong_units_are_rejected(b):
    with pytest.raises(ValueError):geometry(b)

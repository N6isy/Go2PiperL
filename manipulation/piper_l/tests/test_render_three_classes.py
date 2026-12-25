import numpy as np
from tools.render_tabletop_plan import object_outline

def test_each_object_renders_its_own_geometry_without_cube_only_fields():
    cube=dict(target_class='yellow_cube',geometry_quality=dict(top_corners_base_m=[[0,0,0],[1,0,0],[1,1,0],[0,1,0]]))
    points,closed=object_outline(cube);assert points.shape==(4,3) and closed
    zucchini=dict(target_class='zucchini',geometry_quality=dict(middle_segment_base_m=[[0,0,0],[1,0,0]]))
    points,closed=object_outline(zucchini);assert points.shape==(2,3) and not closed
    bowl=dict(target_class='bowl',geometry_quality=dict(body_top_center_m=[0,0,.05],radius_m=.058),table=dict(normal=[0,0,1]))
    points,closed=object_outline(bowl)
    assert closed and points.shape==(65,3)
    assert np.allclose(points[:,2],.05)
    assert np.allclose(np.linalg.norm(points[:,:2],axis=1),.058)

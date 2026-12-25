import numpy as np
import pytest
from piper_l_task.tabletop import table_plane
from piper_l_task.support_normal import orientation


def test_factory_normal_with_calibrated_height_is_not_a_fixed_table():
    k=dict(fx=500.,fy=500.,cx=160.,cy=120.,width=320,height=240)
    v,u=np.indices((240,320));rays=np.stack([(u-160)/500,(v-120)/500,np.ones_like(u)],axis=-1)
    n=np.array([.03,-.02,1.]);n/=np.linalg.norm(n)
    factory=.25/(rays@n);calibrated=factory*1.02
    # Metric-range restriction removes a side of the support patch.
    calibrated[:,250:]=np.nan
    t=np.eye(4)
    p=table_plane(calibrated,k,t,orientation_depth_m=factory)
    assert p['normal_estimator']=='factory_depth_orientation_calibrated_offset'
    assert p['normal']==pytest.approx(n,abs=1e-6)
    assert p['offset_m']==pytest.approx(-.255,abs=1e-6)
    # Changing the support height re-estimates it, without any base-XYZ anchor.
    moved=table_plane(calibrated*1.01,k,t,orientation_depth_m=factory*1.01)
    assert moved['offset_m']==pytest.approx(-.255*1.01,abs=1e-6)


def test_normal_is_invariant_to_uniform_depth_scale():
    x,y=np.meshgrid(np.linspace(-.1,.1,25),np.linspace(-.1,.1,25));z=.3+.03*x-.02*y
    cloud=np.c_[x.ravel(),y.ravel(),z.ravel()]
    a,_=orientation(cloud,[0,0,1]);b,_=orientation(cloud*1.03,[0,0,1])
    assert a==pytest.approx(b,abs=1e-8)
    with pytest.raises(ValueError):orientation(cloud[:12],[0,0,1])


def test_pick_place_handoffs_never_command_a_transport_pose():
    from piper_l_task.carry_return import pick_place_stages
    start=[0.]*6;lift=[[.01]*6,[.02]*6];stages=pick_place_stages(start,lift,.095)
    assert [s['phase']for s in stages]==['lift','carry','return_to_lift','replace','open_release','retreat']
    for s in stages[1:3]:
        assert s['from_joints_rad']==s['goal_joints_rad']==lift[-1]
        assert s['operation']=='STATIONARY_PAYLOAD_HOLD'
    assert stages[3]['goal_joints_rad']==start


def test_clipping_cannot_relabel_foreground_as_support():
    k=dict(fx=500.,fy=500.,cx=160.,cy=120.,width=320,height=240)
    factory=np.full((240,320),.5);factory[:,:48]=.25
    metric=np.full_like(factory,np.nan);metric[:,:48]=.255
    with pytest.raises(ValueError,match='raw support plane'):
        table_plane(metric,k,np.eye(4),orientation_depth_m=factory)


def test_qualified_gate_recomputes_evidence_in_standalone_process():
    import subprocess,sys,json
    from pathlib import Path
    root=Path(__file__).resolve().parents[1]
    result=subprocess.run([sys.executable,str(root/'tools/check_sensor_geometry.py'),'--profile',str(root/'config/grasp_sensor_calibration.json')],capture_output=True,text=True)
    assert result.returncode==0,result.stdout+result.stderr
    report=json.loads(result.stdout)
    assert report['status']=='RGBD_POINT_CHAIN_CONSISTENCY_PASS'
    assert report['max_corner_error_m']<=.003 and report['max_normal_error_deg']<=1
    assert not report['calibration_refitted'] and not report['hardware_execution_permitted']


def test_a_different_extrinsic_or_estimator_cannot_reuse_rgbd_qualification():
    import copy,json
    from pathlib import Path
    from piper_l_task.sensor_geometry import require_qualified
    root=Path(__file__).resolve().parents[1];profile=json.loads((root/'config/grasp_sensor_calibration.json').read_text())
    changed=copy.deepcopy(profile);changed['flange_from_camera_optical'][0][3]+=.015
    with pytest.raises(ValueError,match='source changed'):require_qualified(changed,root)
    changed=copy.deepcopy(profile);changed['normal_estimator']='another_estimator'
    with pytest.raises(ValueError,match='estimator differs'):require_qualified(changed,root)

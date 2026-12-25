from copy import deepcopy
from types import SimpleNamespace
import numpy as np
import pytest
from piper_l_task.tabletop import camera_transform,table_plane,cube_geometry
from piper_l_task.model import PiperLModel
from piper_l_task.bench_tabletop_observe import observe_path,BenchTabletopObserve
from test_incremental_zero import Rig


def observation():
    k=dict(fx=500.,fy=500.,cx=128.,cy=128.,width=256,height=256)
    t=np.eye(4);t[:3,:3]=np.diag([1.,-1.,-1.]);t[:3,3]=[0.,.4,.5]
    depth=np.full((256,256),.5);mask=np.zeros((256,256),bool);mask[100:156,100:156]=True
    depth[mask]=.45
    det=SimpleNamespace(class_name='yellow_cube',accepted=True,depth_verified=True,confidence=.9,
        mask=mask,bbox_xyxy=(100,100,155,155))
    return k,t,depth,det


def test_depth_table_and_four_cube_candidates_use_base_frame():
    k,t,depth,det=observation();plane=table_plane(depth,k,t,det.mask)
    assert plane['offset_m']==pytest.approx(0.,abs=1e-8)
    obj,options,quality=cube_geometry(depth,k,t,det,plane)
    assert obj.surface_center_m[2]==pytest.approx(.05)
    assert len(options)==4 and all(c.opening_m==pytest.approx(.06) for c in options)
    assert all(c.grasp[2,3]==pytest.approx(.038) and c.grasp[2,2]==pytest.approx(-1.) for c in options)


def test_depth_selects_top_pixels_but_d1_plane_projection_controls_xy():
    k,t,depth,det=observation();plane=table_plane(depth,k,t,det.mask)
    original,_,_=cube_geometry(depth,k,t,det,plane)
    # Within the verified top-face band, axial depth noise must not inflate
    # rectangle size or move its centre. Gross depth failures still reject.
    rng=np.random.default_rng(17)
    depth[det.mask]+=rng.uniform(-.003,.003,det.mask.sum())
    noisy,_,_=cube_geometry(depth,k,t,det,plane)
    assert noisy.surface_center_m==pytest.approx(original.surface_center_m,abs=1e-8)


def test_partial_calibrated_depth_does_not_shrink_complete_rgb_cube():
    k,t,depth,det=observation();plane=table_plane(depth,k,t,det.mask)
    expected,_,_=cube_geometry(depth,k,t,det,plane)
    # Lose one side of metric depth, while the complete RGB silhouette remains.
    depth[100:156,100:132]=np.nan
    actual,_,quality=cube_geometry(depth,k,t,det,plane)
    assert actual.surface_center_m==pytest.approx(expected.surface_center_m,abs=1e-8)
    assert quality['outline_method']=='complete_rgb_outline_with_verified_top_depth'
    assert min(quality['depth_selected_sides_m'])<.65*.05
    assert min(quality['top_sides_m'])>=.65*.05


def test_tiny_valid_patch_cannot_authorize_rgb_only_grasp_geometry():
    k,t,depth,det=observation();plane=table_plane(depth,k,t,det.mask)
    depth[det.mask]=np.nan;depth[110:120,110:120]=.45
    with pytest.raises(ValueError,match='top-height support'):cube_geometry(depth,k,t,det,plane)


def test_complete_rgb_outline_still_rejects_wrong_physical_size():
    k,t,depth,det=observation();plane=table_plane(depth,k,t,det.mask)
    det.mask[70:186,70:186]=True;depth[det.mask]=np.nan
    det.bbox_xyxy=(70,70,185,185);depth[70:186,70:125]=.45
    with pytest.raises(ValueError,match='shape/scale'):cube_geometry(depth,k,t,det,plane)


def test_recorded_cube_with_partial_depth_has_full_outline_but_keeps_known_width():
    import json
    from pathlib import Path
    data=np.load(Path(__file__).parent/'fixtures/cube_partial_depth_20261111.npz')
    det=SimpleNamespace(class_name='yellow_cube',accepted=True,depth_verified=True,confidence=.968,
        mask=data['mask'],bbox_xyxy=data['bbox'])
    obj,options,quality=cube_geometry(data['depth'],json.loads(str(data['intrinsics'])),data['camera'],
        det,json.loads(str(data['plane'])))
    assert obj.width_m==.05 and len(options)==4
    assert quality['outline_method']=='complete_rgb_outline_with_verified_top_depth'
    assert min(quality['depth_selected_sides_m'])==pytest.approx(.0313165,abs=1e-6)
    assert min(quality['top_sides_m'])>.05


@pytest.mark.parametrize('fault',['clipped','wrong_class','no_depth','wrong_size'])
def test_unsafe_or_partial_target_never_generates_grasp(fault):
    k,t,depth,det=observation();plane=table_plane(depth,k,t,det.mask)
    if fault=='clipped':det.bbox_xyxy=(100,100,155,255)
    if fault=='wrong_class':det.class_name='bowl'
    if fault=='no_depth':det.depth_verified=False
    if fault=='wrong_size':depth[det.mask]=.40
    with pytest.raises(ValueError):cube_geometry(depth,k,t,det,plane)


def test_hand_eye_uses_actual_flange_fk_and_rejects_mismatched_camera():
    k,_,_,_=observation()
    f=PiperLModel(flange_from_tcp=np.eye(4)).fk((0.,)*6)
    sample=dict(kind='STATIONARY_TABLETOP_RGBD',units='m_rad',stationary_span_s=.5,
        joint_camera_max_delta_s=.002,max_stationary_range_deg=.01,joints_rad=[0.]*6,base_from_flange=f.tolist())
    metadata=dict(camera=dict(serial_number='test'),intrinsics=k,original_distortion_coefficients=[0]*5)
    he=dict(status='NUMERIC_FIT_AND_HELD_OUT_PASS',camera_serial='test',parent_frame='link6',
        child_frame='piper_l_camera_color_optical_frame',color_intrinsics=k,flange_from_camera_optical=np.eye(4).tolist())
    assert np.allclose(camera_transform(sample,metadata,he),f)
    for changed in ('serial','time','intrinsics','FK'):
        s,m=deepcopy(sample),deepcopy(metadata)
        if changed=='serial':m['camera']['serial_number']='other'
        if changed=='time':s['joint_camera_max_delta_s']=.1
        if changed=='intrinsics':m['intrinsics']['fx']+=1
        if changed=='FK':s['base_from_flange'][0][3]+=.01
        with pytest.raises(ValueError):camera_transform(s,m,he)


def test_fixed_observation_uses_only_J5_and_feedback_hold():
    r=Rig();r.q=r.m=tuple(np.radians([90,0,0,0,0,0]))
    policy=BenchTabletopObserve(r,r.read,clock=lambda:r.t,sleep=r.sleep,emit=lambda p,s:r.events.append(p),speed_percent=1)
    policy.observe(15)
    assert len(r.targets)==15 and r.events[-1]=='TABLETOP_OBSERVATION_POSE_HELD'
    assert all(np.allclose([q[i] for i in (0,1,2,3,5)],[np.pi/2,0,0,0,0]) for q in r.targets)
    assert len(observe_path(r.q,0))==15
    with pytest.raises(ValueError):observe_path(r.q,30)


def test_continuous_observation_streams_only_J5_then_holds():
    r=Rig();r.q=r.m=tuple(np.radians([90,0,0,0,0,0]))
    policy=BenchTabletopObserve(r,r.read,clock=lambda:r.t,sleep=r.sleep,
        emit=lambda p,s:r.events.append(p),speed_percent=1)
    policy.observe(15,continuous=True)
    assert len(r.targets)>=300
    assert r.events[-1]=='TABLETOP_OBSERVATION_POSE_HELD'
    assert all(np.allclose([q[i] for i in (0,1,2,3,5)],[np.pi/2,0,0,0,0]) for q in r.targets)
    assert all(max(abs(a-b) for a,b in zip(x,y))<=np.radians(.051)
               for x,y in zip(r.targets,r.targets[1:]))

import copy
import json
from pathlib import Path
import numpy as np
import pytest
from piper_l_task.geometry import xyz_rpy
from piper_l_task.model import PiperLModel
from piper_l_task.sensor_geometry import derive,require_live_profile,audit_captures,qualification,require_qualified
from piper_l_task.sensor_gate import require_report


def captures():
    model=PiperLModel(flange_from_tcp=np.eye(4))
    hand=xyz_rpy([-.07,.04,.03],[.1,-.2,.3]);fixed=xyz_rpy([.1,.45,.01],[0,0,0])
    anchor=np.radians([88,116,-102,1,78,1]);samples=[]
    for i,(axis,delta) in enumerate(((4,0),(4,10),(4,-10),(5,6),(5,-6),(6,26),(6,-20))):
        q=anchor.copy();q[axis-1]+=np.radians(delta);F=model.fk(q)
        samples.append(dict(units='m_rad',joints_rad=q.tolist(),base_from_flange=F.tolist(),
            camera_optical_from_board=(np.linalg.inv(F@hand)@fixed).tolist(),
            board=dict(inner_columns=11,inner_rows=8,square_m=.006),
            camera_stamp_s=100+i,reprojection_rms_px=.2,stationary_span_s=.5,
            joint_camera_max_delta_s=.001,max_stationary_range_deg=.01))
    return dict(flange_from_camera_optical=hand.tolist()),samples,model


def test_qualification_is_about_sensor_consistency_not_saved_tcp_coordinates():
    p,s,m=captures();a=audit_captures(p,s,m)
    assert a['status']=='SENSOR_CHAIN_CONSISTENCY_PASS'
    # Changing world origin, equally for all robot captures, cannot change
    # eye-in-hand consistency or introduce a forbidden task position.
    original=m.fk
    delta=xyz_rpy([.3,-.4,-.5],[0,0,0])
    m.fk=lambda q:delta@original(q)
    for x in s:x['base_from_flange']=m.fk(x['joints_rad']).tolist()
    b=audit_captures(p,s,m)
    assert b['status']==a['status']
    assert not b['support_plane_used_for_validation'] and not b['hardware_execution_permitted']


def test_wrong_frozen_extrinsic_and_duplicate_views_cannot_qualify():
    p,s,m=captures();p['flange_from_camera_optical']=(np.array(p['flange_from_camera_optical'])@xyz_rpy([.015,0,0],[0,.15,0])).tolist()
    assert audit_captures(p,s,m)['status']=='SENSOR_CHAIN_VALIDATION_FAILED'
    with pytest.raises(ValueError,match='distinct'):audit_captures(p,[s[0]]*4,m)
    p,s,m=captures()
    same=[dict(s[0],camera_stamp_s=100+i) for i in range(4)]
    result=audit_captures(p,same,m)
    assert 'rotation' in result['reasons'][0]


def test_sensor_only_profile_preserves_metric_parameters_and_original_evidence(tmp_path):
    base=tmp_path/'old.json'
    original=dict(kind='NEAR_FIELD_AXIAL_HEIGHT_CALIBRATION',independent_height_pass=True,
        independent_depth_pass=True,original_numeric_held_out_pass=True,hardware_execution_permitted=False,
        source_sha256={},depth_multiplier=1.0229,flange_from_camera_optical=np.eye(4).tolist(),
        registered_table={'normal':[0,0,1],'offset_m':.02},workcell_table_reference={'old':True})
    base.write_text(json.dumps(original));p=derive(base,tmp_path)
    assert p['depth_multiplier']==original['depth_multiplier']
    assert p['flange_from_camera_optical']==original['flange_from_camera_optical']
    assert 'registered_table' not in p and 'workcell_table_reference' not in p
    assert json.loads(base.read_text())==original
    require_live_profile(p)
    assert qualification(p,tmp_path)['status']=='SENSOR_CHAIN_UNVERIFIED'
    with pytest.raises(ValueError,match='UNVERIFIED'):require_qualified(p,tmp_path)
    with pytest.raises(ValueError,match='diagnostic'):require_live_profile(original)


def test_diagnostic_grasp_cannot_cross_sdk_gate(tmp_path,monkeypatch):
    import piper_l_task.sensor_gate as gate
    monkeypatch.setattr(gate.subprocess,'run',lambda *a,**k:pytest.fail('diagnostic must fail before subprocess'))
    with pytest.raises(ValueError,match='diagnostic'):require_report(dict(diagnostic_only=True),tmp_path)


def test_validation_bindings_are_not_mistaken_for_fit_data_and_flags_cannot_fake_pass(tmp_path,monkeypatch):
    import piper_l_task.sensor_geometry as module
    p,samples,model=captures()
    p.update(kind='NEAR_FIELD_AXIAL_HEIGHT_CALIBRATION',independent_height_pass=True,independent_depth_pass=True,
        original_numeric_held_out_pass=True,hardware_execution_permitted=False,source_sha256={},
        camera_serial='simulation',color_intrinsics=dict(fx=500.,fy=500.,cx=100.,cy=100.,width=200,height=200),
        factory_depth_scale_m=.001,original_flange_from_camera_optical=p['flange_from_camera_optical'],
        depth_multiplier=1.02,valid_raw_depth_m=[.209,.269],maximum_tool_tilt_deg=5)
    source=tmp_path/'original.json';source.write_text(json.dumps(p));profile=derive(source,tmp_path)
    code=tmp_path/'sensor_geometry.py';code.write_text('synthetic code binding fixture')
    model.urdf=tmp_path/'model.urdf';model.urdf.write_text('synthetic model binding fixture')
    monkeypatch.setattr(module,'__file__',str(code));monkeypatch.setattr(module,'PiperLModel',lambda **k:model)
    files=[code,model.urdf];names=[]
    for i,s in enumerate(samples):
        folder=tmp_path/f'pose_{i}';folder.mkdir();f=folder/'sample.json';meta=folder/'camera_metadata.json'
        f.write_text(json.dumps(s));meta.write_text(json.dumps(dict(serial='simulation',intrinsics=p['color_intrinsics'])))
        names.append(str(f.relative_to(tmp_path)));files.extend((f,meta))
    evidence=dict(kind='PIPER_L_SENSOR_CHAIN_EVIDENCE',sensor_signature=module.sensor_signature(profile),
        samples=names,source_sha256={str(f.relative_to(tmp_path)):module.sha(f) for f in files})
    path=tmp_path/'evidence.json';path.write_text(json.dumps(evidence))
    profile['source_sha256'].update(evidence['source_sha256'])  # Validation binding, not fitting inputs.
    profile['sensor_chain_validation']=dict(file=path.name,sha256=module.sha(path))
    assert require_qualified(profile,tmp_path)['status']=='SENSOR_CHAIN_CONSISTENCY_PASS'
    badfile=tmp_path/names[1];bad=json.loads(badfile.read_text());bad['camera_optical_from_board'][0][3]+=.01
    badfile.write_text(json.dumps(bad));evidence['source_sha256'][names[1]]=module.sha(badfile)
    evidence['status']='SENSOR_CHAIN_CONSISTENCY_PASS'  # This claim must be ignored.
    path.write_text(json.dumps(evidence));profile['sensor_chain_validation']['sha256']=module.sha(path)
    with pytest.raises(ValueError,match='UNVERIFIED'):require_qualified(profile,tmp_path)

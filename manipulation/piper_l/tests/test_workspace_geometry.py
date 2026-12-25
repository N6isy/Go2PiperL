"""Calibration faults must not turn into task-location rules or fake permits."""
import copy
import hashlib
import json
from types import SimpleNamespace

import numpy as np
import pytest

from piper_l_task.geometry import xyz_rpy
from piper_l_task.workspace_geometry import audit, check_table, GeometryValidationRequired


class Model:
    flange_from_tcp = np.eye(4)
    def validate(self, q): return np.asarray(q)
    def fk(self, q): return xyz_rpy(q[:3], q[3:])


def data():
    model=Model(); hand=xyz_rpy([.01,.02,.03],[.1,-.2,.3])
    board=xyz_rpy([.05,.25,.002],[0,0,0])
    geometry=dict(inner_columns=11,inner_rows=8,square_m=.006)
    poses=[[-.12,.2,.15,0,0,0],[.12,.2,.15,.1,0,0],
           [.12,.4,.20,0,.1,0],[-.12,.4,.20,0,0,.1]]
    items=[]
    for i,q in enumerate(poses):
        F=model.fk(q)
        s=dict(board=geometry,reprojection_rms_px=.2,joint_camera_max_delta_s=.001,
            max_stationary_range_deg=.01,stationary_span_s=.5,camera_stamp_s=100+i,
            hardware_execution_permitted=False,joints_rad=q,base_from_flange=F.tolist(),
            camera_optical_from_board=(np.linalg.inv(F@hand)@board).tolist())
        items.append(dict(role='anchor' if i==0 else 'validation',sample=s))
    profile=dict(flange_from_camera_optical=hand.tolist(),
        workcell_table_reference=dict(normal=[0,0,1],offset_m=0))
    physical=dict(kind='INDEPENDENT_BASE_FROM_BOARD_MEASUREMENT',frame='piper_l_base',units='m_rad',
        board=geometry,derived_from_camera_or_fk=False,max_point_uncertainty_m=.0005,
        base_from_board=board.tolist(),board_surface_above_table_m=.002)
    return profile,items,model,physical


def evaluate(p,items,model,physical):
    return audit(p,items,model,source_ids=[str(i) for i in range(len(items))],physical_reference=physical)


def test_independent_geometry_pass_does_not_issue_motion_authority():
    p,s,m,r=data(); out=evaluate(p,s,m,r)
    assert out['status']=='VALIDATED_MEASURED_COVERAGE'
    assert out['independent_absolute_corner_error_m']<1e-12
    assert not out['hardware_execution_permitted'] and not out['physical_full_pose_verified']
    assert not out['calibration_refitted']


def test_repeatable_table_and_numeric_fit_are_not_absolute_position_validation():
    p,s,m,r=data()
    # This error is shared by all predictions: origin spread alone looks good.
    p['flange_from_camera_optical'][2][3]+=.006
    for x in s:x['sample']['joints_rad'][3:]=[0,0,0]
    # Construct internally consistent synchronized observations with the true H.
    truth=np.asarray(p['flange_from_camera_optical']).copy();truth[2,3]-=.006
    for x in s:
        F=m.fk(x['sample']['joints_rad']);x['sample']['base_from_flange']=F.tolist()
        x['sample']['camera_optical_from_board']=(np.linalg.inv(F@truth)@r['base_from_board']).tolist()
    out=evaluate(p,s,m,r)
    assert max(x['origin_error_m'] for x in out['metrics'])<1e-12
    assert out['status']=='BLOCKED_CROSS_POSE_GEOMETRY'
    assert out['independent_absolute_corner_error_m']==pytest.approx(.006)


def test_no_physical_reference_cannot_mint_a_validated_profile():
    p,s,m,r=data();out=evaluate(p,s,m,None)
    assert out['status']=='BLOCKED_CROSS_POSE_GEOMETRY'
    assert 'independent' in out['reasons'][0]


@pytest.mark.parametrize('fault',['time','moving','fk','repeat','orientation','scale'])
def test_faults_are_rejected_or_reported_without_refitting(fault):
    p,s,m,r=data()
    if fault=='time':s[1]['sample']['joint_camera_max_delta_s']=.1
    elif fault=='moving':s[1]['sample']['max_stationary_range_deg']=1
    elif fault=='fk':s[1]['sample']['base_from_flange'][0][3]+=.01
    elif fault=='repeat':s[1]['sample']['camera_stamp_s']=s[0]['sample']['camera_stamp_s']
    elif fault=='orientation':
        b=np.array(s[1]['sample']['camera_optical_from_board']);b[:3,:3]=b[:3,:3]@xyz_rpy([0,0,0],[0,0,.05])[:3,:3]
        s[1]['sample']['camera_optical_from_board']=b.tolist()
    else:s[1]['sample']['board']=dict(s[1]['sample']['board'],square_m=.06)
    try:out=evaluate(p,s,m,r)
    except ValueError:return
    assert out['status']=='BLOCKED_CROSS_POSE_GEOMETRY'


def reference(tmp_path):
    f=tmp_path/'manual.json';f.write_text('{}')
    return dict(kind='FIXED_WORKCELL_TABLE_WITH_LIVE_RECHECK',source_manual_profile='manual.json',
        source_manual_sha256=hashlib.sha256(f.read_bytes()).hexdigest(),physical_full_pose_verified=False,
        hardware_execution_permitted=False,normal=[0,0,1],offset_m=0,reference_tcp_pose=np.eye(4).tolist(),
        maximum_horizontal_shift_m=.065,maximum_orientation_change_deg=5)


def test_legacy_limit_is_identified_as_calibration_not_target_or_ik_failure(tmp_path):
    p=dict(workcell_table_reference=reference(tmp_path));pose=np.eye(4);pose[0,3]=.10
    with pytest.raises(GeometryValidationRequired) as exc:check_table(p,pose,tmp_path)
    assert 'not target out of reach' in str(exc.value)
    assert exc.value.detail['legacy_horizontal_limit_m']==.065
    check_table(p,np.eye(4),tmp_path)


def test_measured_coverage_can_cross_old_radius_but_never_extrapolates(tmp_path,monkeypatch):
    from piper_l_task import workspace_geometry as module
    f=tmp_path/'evidence.json';f.write_text('{}');p=dict(workcell_table_reference=reference(tmp_path),
        flange_from_camera_optical=np.eye(4).tolist(),depth_multiplier=1.02,
        valid_raw_depth_m=[.209,.269],maximum_tool_tilt_deg=5)
    original=copy.deepcopy(p)
    p['workspace_geometry_evidence']=dict(file=f.name,sha256=hashlib.sha256(f.read_bytes()).hexdigest())
    report=dict(status='VALIDATED_MEASURED_COVERAGE',tcp_xy_polygon_m=[[-.2,-.2],[.2,-.2],[.2,.2],[-.2,.2]],
                tcp_height_interval_m=[0,.3],coverage_reference_rotation=np.eye(3).tolist(),
                pose_features=[[x,y,z,0,0,0] for x in (-.2,.2) for y in (-.2,.2) for z in (0,.3)])
    monkeypatch.setattr(module,'evaluate_file',lambda *a:(report,original))
    pose=np.eye(4);pose[0,3]=.15;pose[2,3]=.2
    check_table(p,pose,tmp_path)  # Outside 65 mm, inside actual validated evidence.
    pose[0,3]=.21
    with pytest.raises(GeometryValidationRequired,match='no extrapolation'):check_table(p,pose,tmp_path)
    pose[0,3]=.15;pose[:3,:3]=xyz_rpy([0,0,0],[0,0,.02])[:3,:3]
    with pytest.raises(GeometryValidationRequired,match='no extrapolation'):check_table(p,pose,tmp_path)
    pose[:3,:3]=np.eye(3);p['depth_multiplier']=1.04
    with pytest.raises(ValueError,match='mismatch'):check_table(p,pose,tmp_path)


def test_persisted_evidence_recomputes_geometry_and_rejects_source_tampering(tmp_path,monkeypatch):
    from piper_l_task import workspace_geometry as module
    p,items,m,physical=data();m.urdf=tmp_path/'model.urdf';m.urdf.write_text('synthetic model fixture')
    implementation=tmp_path/'workspace_geometry.py';implementation.write_text('synthetic implementation binding')
    monkeypatch.setattr(module,'__file__',str(implementation))
    monkeypatch.setattr(module,'PiperLModel',lambda **kw:m)
    tcp=tmp_path/'config/tcp_nominal_stock.json';tcp.parent.mkdir()
    tcp.write_text(json.dumps(dict(flange_from_tcp=np.eye(4).tolist())))
    k=dict(fx=500.,fy=500.,cx=100.,cy=100.,width=200,height=200)
    p.update(kind='NEAR_FIELD_AXIAL_HEIGHT_CALIBRATION',independent_height_pass=True,
        independent_depth_pass=True,original_numeric_held_out_pass=True,hardware_execution_permitted=False,
        source_sha256={},camera_serial='simulation',color_intrinsics=k)
    p['workcell_table_reference']=reference(tmp_path)
    base=tmp_path/'base.json';base.write_text(json.dumps(p))
    doc=tmp_path/'survey.txt';doc.write_text('synthetic independent survey fixture, not real measurements')
    physical['source_sha256']={doc.name:module.digest(doc)}
    survey=tmp_path/'survey.json';survey.write_text(json.dumps(physical))
    sources=[m.urdf,implementation,tcp,base,doc,survey];entries=[]
    for i,item in enumerate(items):
        folder=tmp_path/f'pose_{i}';folder.mkdir();sample=folder/'sample.json';meta=folder/'camera_metadata.json'
        sample.write_text(json.dumps(item['sample']));meta.write_text(json.dumps(dict(serial='simulation',intrinsics=k)))
        sources.extend((sample,meta));entries.append(dict(role=item['role'],file=str(sample.relative_to(tmp_path))))
    manifest=dict(kind='FROZEN_WORKSPACE_GEOMETRY_EVIDENCE',base_profile=base.name,
        physical_reference=survey.name,samples=entries,
        source_sha256={str(f.relative_to(tmp_path)):module.digest(f) for f in sources})
    evidence=tmp_path/'evidence.json';evidence.write_text(json.dumps(manifest))
    report,_=module.evaluate_file(evidence,tmp_path)
    assert report['status']=='VALIDATED_MEASURED_COVERAGE'
    assert not report['hardware_execution_permitted']
    doc.write_text('changed')
    with pytest.raises(ValueError,match='source changed'):module.evaluate_file(evidence,tmp_path)

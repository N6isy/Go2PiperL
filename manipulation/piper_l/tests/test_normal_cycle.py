import hashlib,json,time
from pathlib import Path
from dataclasses import asdict
import numpy as np
import pytest
from piper_l_task.payload_follow import assess
from piper_l_task.normal_grasp import ready_snapshot,contact_evidence
from piper_l_task.workcell_table import check
from piper_l_task.lifecycle import Snapshot


def snapshot():return Snapshot((10.,)*16,(0.,)*6,(0.,)*6,(0.,)*6,(True,)*6,ctrl_mode=1,motion_mode=1)


def test_rgb_follow_distinguishes_attached_object_from_object_left_on_table():
    ref=[200,200,400,400];static=[240,240,360,360]
    assert assess(ref,[202,201,402,401],static)['object_follow_verified']
    assert not assess(ref,static,static)['object_follow_verified']
    assert not assess(ref,ref,ref)['object_follow_verified']  # Insufficient lift/viewpoint separation.
    assert not assess(ref,[500,500,700,700],static)['object_follow_verified']


@pytest.mark.parametrize('target', ['yellow_cube','zucchini','bowl'])
def test_held_detection_associates_with_payload_pixel_not_optical_axis(target):
    from types import SimpleNamespace
    from tools.check_payload_follow import detect

    def candidate(label, y, x, confidence):
        mask=np.zeros((100,100),bool)
        mask[y:y+20,x:x+20]=True
        return SimpleNamespace(class_name=label,mask=mask,confidence=confidence,
                               mask_pixels=400,bbox_xyxy=(x,y,x+20,y+20))
    distractor=candidate(target,40,40,.99)
    held=candidate(target,75,75,.85)
    other_class=candidate('other',80,80,.99)
    wrong_low_confidence=candidate(target,80,80,.60)
    class Perception:
        def process(self, *args):
            return [distractor,held,other_class,wrong_low_confidence],distractor,{}
    color=np.zeros((100,100,3),np.uint8)
    assert detect(color,color[:,:,0],dict(intrinsics={},depth_scale_m=.001),
                  target,(95,95),perception=Perception())==[75.,75.,95.,95.]


@pytest.mark.parametrize('target, width, accepted', [
    ('bowl',.004,True),('bowl',.036,False),
    ('zucchini',.0211,True),('zucchini',.065,False),
    ('yellow_cube',.050,True),
])
def test_automatic_contact_reuses_class_aperture_band(monkeypatch,tmp_path,target,width,accepted):
    from piper_l_task import object_profiles
    actual=object_profiles.profiles()
    monkeypatch.setattr(object_profiles,'profiles',lambda root:actual)
    log=tmp_path/'contact.jsonl'
    log.write_text('{}\n')
    def held(*args):
        return dict(contact_candidate=True,flags=64,width_m=width,
                    reported_force_n=.35,target_class=target),dict(joints=[0.]*6)
    monkeypatch.setattr('piper_l_task.held_revalidation.contact_and_pose',held)
    ref=tmp_path/'reference.json'
    ref.write_text(json.dumps(dict(kind='AUTOMATIC_HELD_CUBE_RGB_REFERENCE',hardware_control_sent=False,
        recorded_replay=False,rgb_target_verified=True,rgb_target_class=target,
        contact_log_sha256=hashlib.sha256(log.read_bytes()).hexdigest(),
        created_wall_s=100.,joints_rad=[0.]*6,bbox=[0,0,20,20])))
    if accepted:
        assert contact_evidence(log,ref,tmp_path,101.)['rgb_target_class']==target
    else:
        with pytest.raises(ValueError,match='contact/reference'):
            contact_evidence(log,ref,tmp_path,101.)


def test_preloaded_verifier_waits_for_request_and_rejects_expired_pose(monkeypatch, tmp_path):
    import io
    import sys
    from tools import check_payload_follow as cli

    ready=tmp_path/'ready';pose=tmp_path/'pose.json';ref=tmp_path/'ref.json';out=tmp_path/'out.json'
    ref.write_text(json.dumps(dict(recorded_replay=False,rgb_target_class='yellow_cube')))
    events=[]

    class Request(io.StringIO):
        def readline(self):
            assert ready.exists()
            assert events==['yellow_cube']
            assert not pose.exists()
            pose.write_text(json.dumps(dict(wall_s=time.time()-6)))
            return super().readline()

    def no_snapshot(*args,**kwargs):
        pytest.fail('expired pose must not fetch a camera snapshot')

    monkeypatch.setattr('piper_l_task.d1_perception.D1Perception',events.append)
    monkeypatch.setattr(cli.urllib.request,'urlopen',no_snapshot)
    monkeypatch.setattr(sys,'stdin',Request('verify\n'))
    monkeypatch.setattr(sys,'argv',['check_payload_follow','verify','--reference',str(ref),
        '--pose',str(pose),'--output',str(out),'--preload-ready',str(ready)])
    assert cli.main()==2
    result=json.loads(out.read_text())
    assert result['object_follow_verified'] is False
    assert result['reason']=='fresh held post-lift pose required'


@pytest.mark.parametrize('stamps, accepted', [
    ([100.1, 100.2], True),   # drop duplicate, accept newer exposure
    ([100.1, 100.1, 100.1], False),
    ([99.7, 99.7, 99.7], False),  # exposure predates the measured lift pose
])
def test_post_lift_snapshot_counts_only_distinct_timing_checked_frames(monkeypatch, stamps, accepted):
    import io
    from tools import check_payload_follow as cli

    intrinsics=dict(fx=1.,fy=1.,cx=0.,cy=0.,width=2,height=2)
    ref=dict(camera_serial='wrist',intrinsics=intrinsics)
    frames=iter(stamps)
    def response(url, timeout):
        frame_time=next(frames)
        # Healthy sensor/host skew despite a slower loopback transfer.
        metadata=dict(frame_stamp_s=frame_time,frame_received_wall_s=frame_time+.1,
                      serial='wrist',intrinsics=intrinsics)
        stream=io.BytesIO()
        np.savez(stream,color_bgr=np.zeros((2,2,3),np.uint8),
                 depth_u16=np.zeros((2,2),np.uint16),metadata_json=json.dumps(metadata))
        stream.seek(0)
        return stream
    monkeypatch.setattr(cli.urllib.request,'urlopen',response)
    monkeypatch.setattr(cli.time,'time',lambda:101.)
    if accepted:
        _,_,metadata=cli.post_lift_snapshot(ref,100.,after_stamp=100.1)
        assert metadata['frame_stamp_s']==100.2
    else:
        with pytest.raises(ValueError,match='after 3 requests'):
            cli.post_lift_snapshot(ref,100.,after_stamp=100.1)


def proof(tmp_path):
    p=tmp_path/'ready.jsonl'
    rows=[]
    for i in range(26):
        t=10+i*.022;s=asdict(snapshot());s['source_times']=[t]*16
        rows.append(dict(phase='normal_readiness_sample',monotonic=t,data=s,gripper=['width',.095,0,64],gripper_stamp=t))
    data=dict(snapshot=rows[-1]['data'],samples=26,duration_s=.55,CAN_transmit=False,wall_s=time.time(),
        boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip())
    rows.append(dict(phase='NORMAL_PASSIVE_GRASP_READINESS_VERIFIED',data=data))
    p.write_text(''.join(json.dumps(r)+'\n' for r in rows))
    return p,data


def test_normal_readiness_is_passive_real_feedback_not_fault_injection(tmp_path):
    p,data=proof(tmp_path)
    assert ready_snapshot(p,time.time())['enabled']==[True]*6
    data['CAN_transmit']=True
    p.write_text(json.dumps(dict(phase='NORMAL_PASSIVE_GRASP_READINESS_VERIFIED',data=data)))
    with pytest.raises(ValueError):ready_snapshot(p,time.time())


@pytest.mark.parametrize('bad',['old','boot','disabled','fault','short'])
def test_readiness_cannot_excuse_missing_hold_or_bad_state(tmp_path,bad):
    p,d=proof(tmp_path)
    if bad=='old':d['wall_s']-=121
    elif bad=='boot':d['boot_id']='old'
    elif bad=='disabled':d['snapshot']['enabled']=[False]*6
    elif bad=='fault':d['snapshot']['driver_fault']=True
    else:d['duration_s']=.2
    p.write_text(json.dumps(dict(phase='NORMAL_PASSIVE_GRASP_READINESS_VERIFIED',data=d)))
    with pytest.raises(ValueError):ready_snapshot(p,time.time())


def test_fixed_workcell_reference_preserves_spatial_domain_and_source_integrity(tmp_path):
    source=tmp_path/'manual.json';source.write_text('{}')
    ref=dict(kind='FIXED_WORKCELL_TABLE_WITH_LIVE_RECHECK',source_manual_profile='manual.json',
        source_manual_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),physical_full_pose_verified=False,
        hardware_execution_permitted=False,normal=[0,0,1],offset_m=0,reference_tcp_pose=np.eye(4).tolist(),
        maximum_horizontal_shift_m=.065,maximum_orientation_change_deg=5)
    check(ref,np.eye(4),tmp_path)
    moved=np.eye(4);moved[0,3]=.066
    with pytest.raises(ValueError,match='outside'):check(ref,moved,tmp_path)
    source.write_text('{"changed":true}')
    with pytest.raises(ValueError,match='changed'):check(ref,np.eye(4),tmp_path)

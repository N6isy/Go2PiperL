import json
import struct
import math
from tools.audit_motion_incident import audit


def test_offline_audit_preserves_sign_changes_and_damping_evidence(tmp_path):
    path=tmp_path/'execute.jsonl'
    rows=[dict(monotonic=1.,phase='command',data=dict(api='move_j',args=[[0.]*6]))]
    for i,(velocity,current,position) in enumerate([(300,100,1200),(-300,200,1201),(300,100,1200)]):
        rows.append(dict(kind='can_rx',id='255',received_mono=1.01+.01*i,
            data=struct.pack('>hhi',velocity,current,position).hex()))
    rows.extend([dict(monotonic=2.,phase='FAULT_STOP_CALL_RETURNED_PHYSICAL_STOP_UNVERIFIED',data={}),
                 dict(monotonic=2.1,phase='FAILED_NO_AUTOMATIC_RETRY',data='timeout'),
                 dict(kind='metadata')])
    path.write_text('\n'.join(json.dumps(r)for r in rows))
    report=audit(path);j5=report['post_target_motor_evidence'][0]
    assert j5['joint']==5 and j5['velocity_sign_reversals']==2
    assert abs(j5['position_range_deg']-math.degrees(.001))<1e-10
    assert report['damping_stop_call_returned'] and not report['physical_root_cause_verified']
    assert not report['hardware_control_sent']

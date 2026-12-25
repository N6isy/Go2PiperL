#!/usr/bin/env python3
"""Saved native MOVE_L targets + installed SDK codec/FK; never connects CAN."""
import argparse,hashlib,json,math,sys
from pathlib import Path
from types import MethodType,SimpleNamespace
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--plan',type=Path,required=True);p.add_argument('--sdk-site',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    if a.output.exists():raise FileExistsError(a.output)
    sys.path.insert(0,str(a.sdk_site.resolve()))
    from importlib.metadata import version
    from pyAgxArm.protocols.can_protocol.drivers.piper.default.driver import Driver
    from piper_l_task.sdk_geometry import SdkGeometry
    from piper_l_task.sdk_cartesian_guard import check_endpoint,encoded_pose
    # Explicit auto_connect=False inside SdkGeometry. No connect() call here.
    sdk=SdkGeometry();sdk.arm.connect=lambda *a,**kw:(_ for _ in ()).throw(AssertionError('offline only'))
    plan=json.loads(a.plan.read_text());entries=[]
    for r in plan['native_short_requests']:
        if r['api']!='move_l':continue
        fields=[]
        fake=SimpleNamespace(_parser=SimpleNamespace(_make_end_pose_ctrl_msgs=lambda **kw:[kw]),
            _maybe_set_motion_mode=lambda mode:None,_send_msgs=lambda msgs:fields.extend(msgs))
        fake._deal_move_p_msgs=MethodType(Driver._deal_move_p_msgs,fake)
        Driver.move_l(fake,list(r['target']))  # Public SDK entry, fake sender only.
        f=fields[0]
        wire=[f[k]/1e6 for k in ('x_um','y_um','z_um')]+[
            math.radians(f[k]/1e3)for k in ('roll_mdeg','pitch_mdeg','yaw_mdeg')]
        if wire!=encoded_pose(r['target']):raise AssertionError('local encoder differs from installed SDK')
        check=check_endpoint(r['target'],r['goal_joints_rad'],sdk)
        entries.append(dict(phase=r['phase'],sdk_encoded_fields=f,check=check,
            local_inverse_joints_deg=[math.degrees(x)for x in check.get('local_inverse_joints_rad',[])]))
    report=dict(kind='SDK_NATIVE_BOUNDARY_OFFLINE_AUDIT',sdk_version=version('pyAgxArm'),
        source_plan_sha256=hashlib.sha256(a.plan.read_bytes()).hexdigest(),entries=entries,
        hardware_control_sent=False,firmware_inverse_proven=False,
        limitation='SDK codec and local mathematical inverse only; not firmware/path/stop qualification')
    a.output.parent.mkdir(parents=True,exist_ok=True)
    a.output.write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(dict(entries=[dict(phase=e['phase'],status=e['check']['status'],
        local_inverse_joints_deg=e['local_inverse_joints_deg'])for e in entries],output=str(a.output),hardware_control_sent=False),ensure_ascii=False,indent=2))


if __name__=='__main__':main()

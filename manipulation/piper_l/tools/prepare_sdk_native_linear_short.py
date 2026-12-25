#!/usr/bin/env python3
"""Prepare bounded native5mm vertical test, no transport or hardware control."""
import argparse,hashlib,json,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))


def prepare(plan,model,sdk):
    import numpy as np
    from scipy.optimize import least_squares
    from scipy.spatial.transform import Rotation
    from piper_l_task.sdk_native_motion import compile_request
    from piper_l_task.sdk_native_linear_short import validate
    from piper_l_task.side_observation import validate_front_short
    validate_front_short(plan);start=np.array(plan['start_joints_rad']);T=model.fk(start);free=[1,2,4]
    lower=start[free]+np.radians([0,-2,0]);upper=start[free]+np.radians([2,0,1]);seed=start.copy();out=[]
    for i in range(1,11):
        goal=T.copy();goal[2,3]+=.005*i/10
        def residual(x):
            q=start.copy();q[free]=x;actual=model.fk(q)
            return np.r_[actual[:3,3]-goal[:3,3],.2*Rotation.from_matrix(goal[:3,:3].T@actual[:3,:3]).as_rotvec()]
        fit=least_squares(residual,np.clip(seed[free],lower+1e-10,upper-1e-10),bounds=(lower,upper),
            xtol=1e-12,ftol=1e-12,gtol=1e-12,max_nfev=300)
        seed=start.copy();seed[free]=fit.x
        if np.linalg.norm(residual(fit.x))>1e-6:raise ValueError('precise bounded vertical IK unavailable')
        out.append(seed.tolist())
    back=list(reversed([start.tolist()]+out[:-1]))
    plan.update(command_joints_rad=out+back,goal_joints_rad=start.tolist(),
        end_tcp_base_m=T[:3,3].tolist(),commissioning_backend='sdk_native_linear_short',cartesian_test_distance_m=.005)
    if 'cube_top_base_m' in plan:
        normal=np.array(plan['support_table']['normal']);top=np.array(plan['cube_top_base_m'])
        clear=min(float((model.fk(q)[:3,3]-top)@normal)for q in [start.tolist()]+out+back)
        if clear<.10:raise ValueError('native linear test too close to unobserved-object envelope')
        plan['minimum_tcp_above_cube_m']=clear
    plan['native_short_requests']=[compile_request(start,out,'lift',model=model,sdk_geometry=sdk),
        compile_request(out[-1],back,'replace',model=model,sdk_geometry=sdk)]
    validate(plan,sdk)
    return plan


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--manifest',type=Path,required=True);p.add_argument('--sdk-site',type=Path,required=True)
    a=p.parse_args();path=a.manifest.resolve();path.relative_to(ROOT/'output')
    if path.with_suffix('.collision.json').exists():raise ValueError('cannot modify already checked plan')
    sys.path.insert(0,str(a.sdk_site.resolve()))
    from piper_l_task.sdk_geometry import SdkGeometry
    from piper_l_task.model import PiperLModel
    from pyAgxArm.utiles.tf import T16_to_pose6
    tcp=json.loads((ROOT/'config/tcp_nominal_stock.json').read_text())['flange_from_tcp']
    plan=prepare(json.loads(path.read_text()),PiperLModel(flange_from_tcp=tcp),SdkGeometry(T16_to_pose6([x for row in tcp for x in row])))
    for name in ('piper_l_task/sdk_native_motion.py','piper_l_task/sdk_cartesian_guard.py','piper_l_task/sdk_native_short.py','piper_l_task/sdk_native_linear_short.py',
                 'tools/prepare_sdk_native_linear_short.py'):
        plan['source_hashes'][name]=hashlib.sha256((ROOT/name).read_bytes()).hexdigest()
    path.write_text(json.dumps(plan,indent=2)+'\n')
    blocked=[r for r in plan['native_short_requests']if r['backend']!='sdk_native']
    print(json.dumps(dict(status='NATIVE_LINEAR_PROPOSAL_BLOCKED'if blocked else 'NATIVE_LINEAR_PROPOSAL_ONLY',
        blocked_phases=[dict(phase=r['phase'],reason=r.get('reason'))for r in blocked],hardware_control_sent=False)))


if __name__=='__main__':main()

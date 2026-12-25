#!/usr/bin/env python3
"""Offline scene smoke test. No hardware driver, SDK connection or motion."""
import argparse,json,math,os,signal,subprocess,sys
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from piper_l_task.go2_segmented_geometry import bound_candidate
from piper_l_task.go2_runtime import load
from piper_l_task.model import PiperLModel

def main():
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    if os.environ.get('ROS_DOMAIN_ID')!='51':raise RuntimeError('isolated domain51 required')
    if a.output.exists():raise FileExistsError(a.output)
    c=load();expected,_=bound_candidate(ROOT)
    scene=json.loads((ROOT/c['stationary_scene']).read_text())
    if scene.get('base_obstacles')!=expected:raise RuntimeError('candidate mismatch')
    model=PiperLModel(flange_from_tcp=json.loads((ROOT/'config/tcp_nominal_stock.json').read_text())['flange_from_tcp'])
    box=next(x for x in expected if x['name']=='go2_official_torso');centre=np.array(box['base_from_box'])[:3,3];half=np.array(box['dimensions_m'])/2
    rng=np.random.default_rng(5);bad=None
    for _ in range(2000):
        q=rng.uniform(model.lower,model.upper)
        if np.all(abs(model.fk(q)[:3,3]-centre)<half*.85):bad=q.tolist();break
    if bad is None:raise RuntimeError('no synthetic body-intersection state')
    a.output.parent.mkdir(parents=True,exist_ok=True)
    with a.output.with_suffix('.log').open('w')as log:
        proc=subprocess.Popen(['bash',str(ROOT/'run_moveit_offline.sh'),'tcp_profile:='+str(ROOT/'config/tcp_nominal_stock.json'),
            'camera_profile:='+str(ROOT/c['camera_profile'])],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        try:
            import rclpy
            from moveit_msgs.srv import GetStateValidity
            rclpy.init();node=rclpy.create_node('piper_go2_offline_scene_check')
            client=node.create_client(GetStateValidity,'/piper_l/check_state_validity')
            if not client.wait_for_service(timeout_sec=15):raise RuntimeError('isolated MoveIt unavailable')
            rows=[]
            side=json.loads((ROOT/'config/side_observation.json').read_text())
            cases=[('forward_zero',[0.]*6),('forward_ready',[0,0,0,0,math.radians(15),0]),
                ('left_ready',[math.pi/2,0,0,0,math.radians(15),0])]
            cases += [(name+'_coarse',np.radians(side['coarse_joints_deg'][name]).tolist())for name in ('left','right')]
            cases += [('synthetic_body_intersection',bad)]
            for label,q in cases:
                req=GetStateValidity.Request();req.robot_state.joint_state.name=[f'joint{i}'for i in range(1,7)]+['gripper']
                req.robot_state.joint_state.position=list(map(float,q))+[.095];req.group_name='arm'
                f=client.call_async(req);rclpy.spin_until_future_complete(node,f,timeout_sec=3)
                if not f.done()or f.result()is None:raise RuntimeError('state-check timeout')
                res=f.result();rows.append(dict(case=label,valid=res.valid,contacts=[[x.contact_body_1,x.contact_body_2]for x in res.contacts]))
            node.destroy_node();rclpy.shutdown()
            valid=(all(x['valid']for x in rows[:-1])and not rows[-1]['valid']and
                any(any(str(body).startswith('go2_') for body in pair) for pair in rows[-1]['contacts']))
            report=dict(valid=valid,states=rows,hardware_execution=False,scope='segmented 28-part candidate Go2 geometry; no hardware permission')
            a.output.write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report))
            return 0 if valid else 2
        finally:
            if proc.poll()is None:
                os.killpg(proc.pid,signal.SIGINT)
                try:proc.wait(timeout=5)
                except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGTERM);proc.wait(timeout=3)

if __name__=='__main__':raise SystemExit(main())

#!/usr/bin/env python3
"""Isolated MoveIt planning for the original D1 camera-top-down phase only."""
import argparse,json,sys
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from piper_l_task.top_observation import camera_candidates,observation_joint_margin,refine_camera_endpoint,OBSERVATION_JOINT_MARGIN_DEG
from piper_l_task.model import PiperLModel
from piper_l_task.ros_plan_only import plan_request
from piper_l_task.observation_envelope import coarse_obstacle

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--proposal',required=True,type=Path);p.add_argument('--output',required=True,type=Path)
    a=p.parse_args();hint=json.loads(a.proposal.read_text())
    coarse_obstacle(hint)
    hand=json.loads((ROOT/'config/hand_eye_20261024.json').read_text())
    tcp=json.loads((ROOT/'config/tcp_nominal_stock.json').read_text())['flange_from_tcp']
    model=PiperLModel(flange_from_tcp=tcp);q=hint['actual_start_joints_rad']
    ranked=[]
    # Rank reachable camera poses by actual current joint travel, not a saved pose.
    for candidate in camera_candidates(hint,hand['flange_from_camera_optical'],tcp):
        try:
            ik=model.ik(candidate['target_matrix'],q,attempts=2)
            endpoint,_=refine_camera_endpoint(model,ik.joints_rad,candidate['base_from_camera'],hand['flange_from_camera_optical'])
            observation_joint_margin(model,endpoint)
        except ValueError:continue
        cost=float(np.sum((np.array(ik.joints_rad)-q)**2))
        ranked.append((cost,candidate,list(endpoint)))
    results=[]
    # D1 accepts the first feasible configured distance/roll, not minimum travel.
    for cost,candidate,endpoint in ranked:
        request=dict(frame='base_link',tcp_link='tcp_link',synthetic=False,
            require_camera_housing=True,require_camera_mount=True,
            start_joints_rad=q,gripper_opening_m=hint['gripper_width_m'],
            table_plane=hint['table'],include_trajectories=True,return_to_start=False,
            coarse_observation_hint=hint,
            joint_interior_margin_deg=OBSERVATION_JOINT_MARGIN_DEG,
            # The joint goal is freshly solved from this visual camera pose.
            # Avoid a second loose pose-IK sampler choosing a boundary branch.
            waypoints=[dict(phase='top_observe',joint_target=endpoint)])
        try:
            result=plan_request(request)
            positions=result['plans'][0]['positions_rad']
            for point in positions:observation_joint_margin(model,point)
            refined,_=refine_camera_endpoint(model,positions[-1],candidate['base_from_camera'],hand['flange_from_camera_optical'])
            observation_joint_margin(model,refined)
            results.append(dict(success=True,motion_cost=cost,candidate=candidate,request=request,result=result));break
        except Exception as exc:
            results.append(dict(success=False,candidate=candidate,reason=str(exc)))
    report=dict(status='TOP_OBSERVATION_PLAN_ONLY_READY' if results and results[-1]['success'] else 'NO_TOP_OBSERVATION_PLAN',
        source_proposal=str(a.proposal.resolve()),attempts=results,hardware_execution=False)
    with a.output.open('x') as f:json.dump(report,f,indent=2)
    print(json.dumps(dict(status=report['status'],kinematic_candidates=len(ranked),attempts=len(results))),flush=True)
    return 0 if report['status']=='TOP_OBSERVATION_PLAN_ONLY_READY' else 2

if __name__=='__main__':raise SystemExit(main())

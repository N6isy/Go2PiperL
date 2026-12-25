#!/usr/bin/env python3
"""Plan all tabletop cube phases from a recorded actual pose; never execute."""
import argparse,json,os
from pathlib import Path
import sys
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from piper_l_task.ros_plan_only import plan_request
from piper_l_task.model import PiperLModel


def ranked_candidates(proposal):
    """D1 quarter-turn search: feasible downstream IK, then joint-motion cost."""
    root=Path(__file__).resolve().parents[1]
    model=PiperLModel(flange_from_tcp=json.loads((root/'config/tcp_nominal_stock.json').read_text())['flange_from_tcp'])
    start=np.asarray(proposal['actual_start_joints_rad']);ranked=[]
    weights=np.array([1,1,1,1,2,1.])
    for candidate in proposal['candidates']:
        try:
            pre=model.ik(candidate['pregrasp'],start)
            model.ik(candidate['grasp'],pre.joints_rad,attempts=2)
            cost=float(np.sum(weights*(np.array(pre.joints_rad)-start)**2))
            ranked.append((cost,candidate))
        except ValueError:continue
    if not ranked:raise ValueError('no candidate has pregrasp and downstream grasp IK')
    return sorted(ranked,key=lambda pair:pair[0])


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--proposal',required=True,type=Path);p.add_argument('--output',required=True,type=Path)
    p.add_argument('--pregrasp-only',action='store_true',help='single observed no-contact path; later stages planned from new feedback')
    a=p.parse_args();proposal=json.loads(a.proposal.read_text())
    if proposal.get('status')!='GEOMETRY_PROPOSAL_ONLY' or proposal.get('target_class') not in ('yellow_cube','bowl','zucchini'):
        raise ValueError('accepted real yellow-cube geometry required')
    results=[]
    for motion_cost,candidate in ranked_candidates(proposal):
        request=dict(frame='base_link',tcp_link='tcp_link',synthetic=False,
            require_camera_housing=True,require_camera_mount=True,
            start_joints_rad=proposal['actual_start_joints_rad'],
            gripper_opening_m=proposal['gripper_width_m'],table_plane=proposal['table'],
            include_trajectories=True,return_to_start=not a.pregrasp_only,
            waypoints=([dict(phase='pregrasp',target_matrix=candidate['pregrasp'],cartesian=False)]
                if a.pregrasp_only else
                [dict(phase=phase,target_matrix=candidate[key],cartesian=cartesian)
                 for phase,key,cartesian in (('pregrasp','pregrasp',False),('descend','grasp',True),
                    ('lift','lift',True),('lower_for_release','grasp',True),('retreat_empty','pregrasp',True))]))
        try:
            result=plan_request(request,support_report=proposal)
            results.append(dict(candidate_index=candidate['index'],motion_cost=motion_cost,success=True,request=request,result=result))
            break
        except Exception as exc:
            results.append(dict(candidate_index=candidate['index'],success=False,reason=str(exc)))
    report=dict(status='PLAN_ONLY_READY' if results and results[-1]['success'] else 'NO_COMPLETE_PLAN',
        source_proposal=str(a.proposal.resolve()),attempts=results,hardware_execution=False,
        tcp_profile='config/tcp_nominal_stock.json',tcp_physical_accuracy_verified=False,
        capture_joints_not_live_feedback=True)
    report['target_class']=proposal['target_class']
    report['proposed_gripper_events']=[]  # No executable fixed-width commands; fresh class geometry owns closure.
    a.output.write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(dict(status=report['status'],attempts=len(results),hardware_execution=False)),flush=True)
    return 0 if report['status']=='PLAN_ONLY_READY' else 2


if __name__=='__main__':raise SystemExit(main())

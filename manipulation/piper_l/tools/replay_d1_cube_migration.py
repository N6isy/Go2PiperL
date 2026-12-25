#!/usr/bin/env python3
"""Counterfactual position-variation regression using a real saved observation.

Translated targets are synthetic tests of algorithms, NOT new RGB-D evidence,
collision clearance, calibration acceptance or a hardware start/trajectory.
"""
import argparse
import json
from pathlib import Path
import sys

import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT),str(ROOT.parent/'src/d1_manipulation/python')]
from piper_l_task.model import PiperLModel
from piper_l_task.strategies import ObjectGeometry,candidates
from piper_l_task.top_observation import camera_candidates
from piper_l_task.tabletop_finetune import correction
from piper_l_task.full_grasp_offline import build_proposal
from piper_l_task.cube_grasp import cube_from_report
from piper_l_task.height_calibration import hand_eye_for_report


def replay(folder):
    report=json.loads((folder/'analysis/report.json').read_text())
    sample=json.loads((folder/'sample.json').read_text())
    if report['status']!='GEOMETRY_PROPOSAL_ONLY':raise ValueError('successful recorded geometry required')
    hand,_=hand_eye_for_report(report,ROOT)
    tcp=json.loads((ROOT/'config/tcp_nominal_stock.json').read_text())['flange_from_tcp']
    model=PiperLModel(flange_from_tcp=tcp);cube=cube_from_report(report)
    results=[];baseline=None
    for dx,dy in ((0,0),(.03,0),(-.03,0),(0,.03),(0,-.03)):
        n=np.array(cube['normal']);offset=np.array([dx,dy,-(n[0]*dx+n[1]*dy)/n[2]])
        top=np.array(cube['top_base_m'])+offset
        hint=dict(kind='PIPER_L_COARSE_VIEW_HINT',grasp_geometry_valid=False,
            object_geometry=dict(surface_center_m=top.tolist()),table=report['table'])
        view=next(camera_candidates(hint,hand['flange_from_camera_optical'],tcp))
        obj=ObjectGeometry('yellow_cube','piper_l_base',tuple(top),tuple(report['object_geometry']['axis']),cube['dimensions_m'][0])
        goals=candidates(obj,'yellow_cube',gravity_up=n)
        if baseline is None:baseline=(view,goals)
        np.testing.assert_allclose(np.asarray(view['target_matrix'])[:3,3]-np.asarray(baseline[0]['target_matrix'])[:3,3],offset,atol=1e-10)
        for a,b in zip(goals,baseline[1]):
            np.testing.assert_allclose(a.grasp[:3,3]-b.grasp[:3,3],offset,atol=1e-10)
        q=sample['joints_rad'];errors=[];result=dict(offset_m=offset.tolist(),viewpoint_and_grasp_translate_correctly=True)
        try:
            for i in range(7):
                step=correction(model,q,top,n,preserve_precision=True);errors.append(step['error_m'])
                if step['aligned']:break
                q=step['commands'][-1]
            if not step['aligned']:raise ValueError('bounded correction did not converge')
            shifted=json.loads(json.dumps(cube));shifted['top_base_m']=top.tolist()
            # Other object pose fields must describe this same translated cube.
            pose=np.asarray(shifted['pose_base']);pose[:3,3]+=offset;shifted['pose_base']=pose.tolist()
            proposal=build_proposal(model,q,top,n,cube_width_m=shifted['dimensions_m'][0],
                initial_opening_m=sample['gripper_width_m'],cube=shifted)
            result.update(status='DYNAMIC_IK_AND_VISUAL_CORRECTION_PASS',errors_m=errors,
                command_count=proposal['command_count'],stage_count=proposal['stage_count'])
        except ValueError as exc:
            result.update(status='DYNAMIC_GEOMETRY_PASS_IK_OR_CORRECTION_BLOCKED',reason=str(exc),errors_m=errors)
        results.append(result)
    return dict(kind='D1_PIPER_POSITION_VARIATION_REGRESSION',source_observation=str(folder),
        synthetic_target_offsets=True,recorded_replay=True,collision_checked=False,
        hardware_execution_permitted=False,hardware_control_sent=False,scenarios=results)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--observation',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    a=p.parse_args();result=replay(a.observation.resolve())
    with a.output.open('x') as f:json.dump(result,f,indent=2)
    print(json.dumps(result,indent=2))


if __name__=='__main__':main()

#!/usr/bin/env python3
"""Replay an EXISTING Go2 coarse observation without CAN, camera or motion.

Uses actual saved FK joint angles, hand-eye registration and RGB-D hint to
choose whether a redundant second top move would have been requested. Reports
conservative fixed-body/cube-envelope overlap separately from real link motion
collision. It does NOT claim a full MoveIt or grasp replay.
"""
import argparse
from collections import Counter
import json
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))


def replay(run,root=ROOT):
    run=Path(run).resolve()
    run.relative_to(Path(root).resolve()/'output')
    obs=run/'top_observe/coarse_hint'
    sample=json.loads((obs/'sample.json').read_text())
    metadata=json.loads((obs/'metadata.json').read_text())
    hint=json.loads((obs/'view_hint.json').read_text())
    hand=json.loads((root/'config/hand_eye_20261024.json').read_text())
    from piper_l_task.coarse_view_handoff import decision
    from piper_l_task.observation_envelope import coarse_obstacle
    result=decision(sample,metadata,hand,hint)
    obstacle=coarse_obstacle(hint)
    config=json.loads((root/'config/go2_camera.json').read_text())
    bodies=[x for x in config['base_obstacles'] if x['name']=='go2_official_torso']
    if len(bodies)!=1:raise ValueError('missing official Go2 torso segment')
    body=bodies[0]
    # Axis-aligned conservative XY overlap PROXY, not a MoveIt collision proof.
    y_edge=body['base_from_box'][1][3]-body['dimensions_m'][1]/2
    separation=abs(obstacle['center'][1]-y_edge)
    overlap=obstacle['radius_m']-separation
    plan=obs/'top_view_plan.json'
    reasons={}
    if plan.is_file():
        data=json.loads(plan.read_text())
        reasons=dict(Counter(str(a.get('reason','unknown')) for a in data.get('attempts',[]) if not a.get('success')))
    return dict(status='RECORDED_COARSE_HANDOFF_REPLAY_ONLY',
        task=str(run),coarse_view=result,
        static_collision_geometry=dict(
            go2_front_y_m=y_edge,observed_target_centre_y_m=obstacle['center'][1],
            conservative_radius_m=obstacle['radius_m'],
            indicative_overlap_m=overlap,
            not_a_moveit_path_collision_proof=True),
        previous_top_planner_failures=reasons,
        hardware_execution=False,all_grasp_phases_replayed=False)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--run',required=True,type=Path)
    a=p.parse_args()
    print(json.dumps(replay(a.run),ensure_ascii=False,indent=2))


if __name__=='__main__':main()

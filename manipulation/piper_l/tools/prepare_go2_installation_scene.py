#!/usr/bin/env python3
"""Regenerate hash-bound segmented scene; require explicit operator trial mode."""
import argparse,json,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from piper_l_task.stationary_installation import digest
from piper_l_task.go2_segmented_geometry import bound_candidate
from piper_l_task.go2_runtime import preserved_hashes

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--attended-trial',action='store_true')
    parser.add_argument('--confirm',default='')
    args=parser.parse_args()
    if args.attended_trial and args.confirm!='ATTENDED_GO2_PIPER_SEGMENTED':
        raise ValueError('explicit attended trial confirmation required')
    c=json.loads((ROOT/'config/go2_runtime.json').read_text())
    camera_file=ROOT/c['camera_profile']
    camera=json.loads(camera_file.read_text())
    parts,meta=bound_candidate(ROOT)
    camera['base_obstacles']=parts
    camera['required_base_obstacles']=[x['name'] for x in parts]
    camera_file.write_text(json.dumps(camera,ensure_ascii=False,indent=2)+'\n')
    names=['vendor/go2_body_reference.json','config/go2_mount_input.json',
           'config/go2_plate_geometry.json','config/go2_leg_pose_stationary.json',
           c['camera_profile'],'piper_l_task/go2_segmented_geometry.py',
           'piper_l_task/offline_scene.py','piper_l_task/stationary_installation.py',
           'tools/run_tabletop_planning.py']
    scene=dict(kind='PIPER_L_GO2_STATIONARY_INSTALLATION',base_mode=7,
         scope='attended stationary Go2 PiPER, 28-part collision model; physical dimensions operator-reported',
         body_reference='vendor/go2_body_reference.json',mount_input='config/go2_mount_input.json',
         scene_model='GO2_28_SEGMENTED_ATTENDED_TRIAL_V1',component_count=28,
         go2_fixed_pair_exclusions=378,base_obstacles=parts,
         preserved_sha256=preserved_hashes(ROOT),
         source_sha256={n:digest(ROOT/n) for n in names},
         model_metadata=meta,nominal_body_model=False,
         physical_mount_registration_verified=False,
         spacer_columns_clearance_verified=False,
         trial_scope='ATTENDED_STATIONARY_SEGMENTED_V1' if args.attended_trial else 'CANDIDATE_ONLY',
         attended_trial_operator_assumptions=dict(arm_base_centered=True,
             plate_dimensions_m=[.24,.16,.002], gap_m=.010,
             small_spacer_fasteners=True),
         hardware_execution_permitted=args.attended_trial,
         physical_cycle_verified=False,link_loss_hold_verified=False,
         wireless_three_rounds_verified=False)
    (ROOT/c['stationary_scene']).write_text(json.dumps(scene,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(dict(status='SEGMENTED_GO2_SCENE_CANDIDATE_CONFIGURED',
                          components=28,fixed_pairs=378,
                          hardware_execution_permitted=args.attended_trial,
                          motion_commands_sent=False)))
if __name__=='__main__':main()

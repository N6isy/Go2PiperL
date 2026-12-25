#!/usr/bin/env python3
"""Fit nine observations, validate three unseen poses and an anchor return."""
import argparse
import json
import math
from pathlib import Path
import sys
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from piper_l_task.calibration import hand_eye,validate_hand_eye


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--batch',required=True,type=Path)
    a=p.parse_args()
    destination=a.batch/'hand_eye_result.json'
    if destination.exists(): raise FileExistsError(destination)
    samples=[json.loads((a.batch/f'pose_{i:02}/sample.json').read_text()) for i in range(1,14)]
    for s in samples:
        if s['joint_camera_max_delta_s']>.03 or s['max_stationary_range_deg']>.15 or s['reprojection_rms_px']>.8:
            raise ValueError('invalid synchronized/stationary board evidence')
        if s['board']!=dict(inner_columns=11,inner_rows=8,square_m=.006): raise ValueError('board geometry changed')
    fit=samples[:9]; unseen=samples[9:12]
    calibration=hand_eye([s['base_from_flange'] for s in fit],[s['camera_optical_from_board'] for s in fit])
    validation=validate_hand_eye([s['base_from_flange'] for s in unseen],
        [s['camera_optical_from_board'] for s in unseen],calibration['flange_from_camera_optical'],
        calibration['base_from_board_fit'])
    anchor_delta=float(np.linalg.norm(np.asarray(samples[0]['camera_optical_from_board'])[:3,3]
        -np.asarray(samples[-1]['camera_optical_from_board'])[:3,3]))
    anchor_pixels=float(np.linalg.norm(np.asarray(samples[0]['image_corners'])-np.asarray(samples[-1]['image_corners']),axis=1).max())
    anchor_joints=math.degrees(float(np.max(np.abs(np.asarray(samples[0]['joints_rad'])-samples[-1]['joints_rad']))))
    mount_translation=float(np.linalg.norm(np.asarray(calibration['flange_from_camera_optical'])[:3,3]))
    passed=bool(calibration['residual_pass'] and validation['residual_pass']
        and anchor_delta<=.003 and anchor_pixels<=2. and anchor_joints<=.15 and mount_translation<.35)
    report=dict(status='NUMERIC_FIT_AND_HELD_OUT_PASS' if passed else 'VALIDATION_FAILED_DO_NOT_APPLY',
        schema_version=1,units='m_rad',fit_pose_ids=list(range(1,10)),held_out_pose_ids=[10,11,12],
        anchor_return_pose_id=13,fit=calibration,held_out=validation,
        anchor_return_delta_m=anchor_delta,anchor_return_max_pixel_delta=anchor_pixels,
        anchor_return_max_joint_delta_deg=anchor_joints,mount_translation_norm_m=mount_translation,
        camera_serial='233622079350',board_moved_during_this_batch_reported=False,
        independently_fitted_on_held_out=False,auto_applied=False,
        hardware_execution_permitted=False,physical_point_accuracy_verified=False)
    destination.write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2),flush=True)
    return 0 if passed else 2


if __name__=='__main__': raise SystemExit(main())

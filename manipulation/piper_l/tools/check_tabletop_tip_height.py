#!/usr/bin/env python3
"""Read-only CAD/visual-plane/ruler consistency report. Never opens CAN or SDK."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from piper_l_task.model import PiperLModel
from piper_l_task.tip_clearance import stock_tip_clearance, compare_height


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--observation', required=True, type=Path)
    p.add_argument('--measured-tip-table-mm', required=True, type=float)
    p.add_argument('--ruler-uncertainty-mm', type=float, default=5.)
    p.add_argument('--output', required=True, type=Path)
    a = p.parse_args()
    if a.output.exists():
        raise FileExistsError(a.output)
    sample_path = a.observation / 'sample.json'
    report_path = a.observation / 'analysis/report.json'
    sample = json.loads(sample_path.read_text())
    report = json.loads(report_path.read_text())
    if (report['status'] != 'GEOMETRY_PROPOSAL_ONLY'
            or report['actual_start_joints_rad'] != sample['joints_rad']):
        raise ValueError('matching successful observation required')
    import numpy as np
    flange = PiperLModel(flange_from_tcp=np.eye(4)).fk(sample['joints_rad'])
    plane = report['table']
    heights = stock_tip_clearance(flange, sample['gripper_width_m'], plane['normal'], plane['offset_m'])
    result = compare_height(min(heights), a.measured_tip_table_mm / 1000,
                            ruler_uncertainty_m=a.ruler_uncertainty_mm / 1000)
    result.update(finger_tip_vertical_heights_m=heights,
                  source_observation=str(a.observation.resolve()),
                  source_camera_stamp_s=sample['camera_stamp_s'],
                  requires_live_pose_match=True, hardware_control_sent=False,
                  source_sha256={str(f.resolve()): hashlib.sha256(f.read_bytes()).hexdigest()
                                 for f in (sample_path, report_path)})
    with a.output.open('x') as f:
        json.dump(result, f, indent=2, ensure_ascii=False)
        f.write('\n')
    print(json.dumps(result, ensure_ascii=False))


if __name__ == '__main__':
    main()

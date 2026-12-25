#!/usr/bin/env python3
"""Replay independent RGB-D sensor-chain validation, never move or fit calibration."""
import argparse,json,sys
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path[:0]=[str(ROOT),str(ROOT.parent/'src/d1_manipulation/python')]
from piper_l_task.rgbd_sensor_validation import evaluate,sha
from piper_l_task.sensor_geometry import derive,sensor_signature
from piper_l_task.model import PiperLModel

def main():
 p=argparse.ArgumentParser(description=__doc__)
 for name in ('batch','output','evidence','report'):p.add_argument('--'+name,type=Path,required=True)
 p.add_argument('--source',type=Path,default=ROOT/'config/height_calibration_20261104_table.json')
 a=p.parse_args();profile=derive(a.source,ROOT);profile['normal_estimator']='factory_depth_orientation_calibrated_offset'
 for f in (a.output,a.evidence,a.report):
  f.resolve().relative_to(ROOT)
  if f.exists():raise FileExistsError(f)
 batch=a.batch.resolve();samples=[batch/'acquisition/start/sample.json',*sorted((batch/'acquisition').glob('pose_*_sample/sample.json'))]
 files=[Path(__file__).resolve(),ROOT/'piper_l_task/rgbd_sensor_validation.py',ROOT/'piper_l_task/support_normal.py',ROOT/'piper_l_task/tabletop.py',ROOT/'piper_l_task/sensor_geometry.py',PiperLModel(flange_from_tcp=np.eye(4)).urdf]
 for f in samples:files.extend([f,f.parent/'camera_metadata.json',f.parent/'camera_snapshot.npz'])
 evidence=dict(kind='PIPER_L_INDEPENDENT_RGBD_SENSOR_EVIDENCE',sensor_signature=sensor_signature(profile),samples=[str(f.relative_to(ROOT)) for f in samples],source_sha256={str(f.relative_to(ROOT)):sha(f) for f in files})
 a.evidence.write_text(json.dumps(evidence,indent=2)+'\n');result=evaluate(profile,a.evidence,ROOT)
 profile['rgbd_point_chain_validation']=dict(file=str(a.evidence.resolve().relative_to(ROOT)),sha256=sha(a.evidence))
 profile['source_sha256'].update(evidence['source_sha256']);profile['source_sha256'][str(a.evidence.resolve().relative_to(ROOT))]=sha(a.evidence)
 a.output.write_text(json.dumps(profile,indent=2)+'\n');a.report.write_text(json.dumps(result,indent=2)+'\n')
 print(json.dumps({k:v for k,v in result.items() if k not in ('observations','source_sha256')},indent=2));return 0 if not result['reasons'] else 2
if __name__=='__main__':raise SystemExit(main())

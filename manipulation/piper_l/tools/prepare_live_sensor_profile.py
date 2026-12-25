#!/usr/bin/env python3
"""Extract unchanged sensor parameters and replay independent validation. No I/O to hardware."""
import argparse,json,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from piper_l_task.sensor_geometry import derive,evaluate,sensor_signature,sha
from piper_l_task.model import PiperLModel
import numpy as np


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--source',type=Path,default=ROOT/'config/height_calibration_20261104_table.json')
    p.add_argument('--batch',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--evidence',type=Path,required=True)
    p.add_argument('--report',type=Path,required=True)
    a=p.parse_args();paths=[x.resolve() for x in (a.output,a.evidence,a.report)]
    for f in paths:
        f.relative_to(ROOT)
        if f.exists():raise FileExistsError(f)
    profile=derive(a.source,ROOT);batch=a.batch.resolve();batch.relative_to(ROOT)
    samples=[batch/'acquisition/start/sample.json',*sorted((batch/'acquisition').glob('pose_*_sample/sample.json'))]
    files=[Path(__file__).resolve(),ROOT/'piper_l_task/sensor_geometry.py',PiperLModel(flange_from_tcp=np.eye(4)).urdf]
    for f in samples:files.extend((f,f.parent/'camera_metadata.json'))
    evidence=dict(kind='PIPER_L_SENSOR_CHAIN_EVIDENCE',sensor_signature=sensor_signature(profile),
        samples=[str(f.relative_to(ROOT)) for f in samples],
        source_sha256={str(f.relative_to(ROOT)):sha(f) for f in files})
    paths[1].parent.mkdir(parents=True,exist_ok=True)
    with paths[1].open('x') as f:json.dump(evidence,f,indent=2)
    report=evaluate(profile,paths[1],ROOT)
    profile['sensor_chain_validation']=dict(file=str(paths[1].relative_to(ROOT)),sha256=sha(paths[1]))
    profile['source_sha256'][str(paths[1].relative_to(ROOT))]=sha(paths[1])
    for f,digest in evidence['source_sha256'].items():profile['source_sha256'][f]=digest
    for path,data in ((paths[0],profile),(paths[2],report)):
        path.parent.mkdir(parents=True,exist_ok=True)
        with path.open('x') as f:json.dump(data,f,indent=2)
    print(json.dumps(report,ensure_ascii=False,indent=2))
    return 0 if report['status']=='SENSOR_CHAIN_CONSISTENCY_PASS' else 2


if __name__=='__main__':raise SystemExit(main())

#!/usr/bin/env python3
"""Prepare a new cube observation proposal, without modifying its source."""
import argparse,json,hashlib,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
sys.path.insert(0,str(ROOT.parent/'src/d1_manipulation/python'))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--proposal',type=Path,required=True)
    p.add_argument('--profile',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True)
    a=p.parse_args()
    if a.output.exists():raise FileExistsError(a.output)
    from piper_l_task.height_calibration import read_profile
    from piper_l_task.sensor_geometry import require_live_profile,require_qualified
    from piper_l_task.fine_observation_depth import adjust
    profile=read_profile(a.profile,ROOT);require_live_profile(profile);require_qualified(profile,ROOT)
    report=json.loads(a.proposal.read_text())
    tcp=json.loads((ROOT/'config/tcp_nominal_stock.json').read_text())['flange_from_tcp']
    result=adjust(report,tcp,profile)
    result['fine_observation_source']=dict(file=str(a.proposal.resolve()),
        sha256=hashlib.sha256(a.proposal.read_bytes()).hexdigest(),profile=str(a.profile.resolve()),
        profile_sha256=hashlib.sha256(a.profile.read_bytes()).hexdigest())
    a.output.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(dict(status='FINE_OBSERVATION_DEPTH_PREDICTED_ONLY',hardware_control_sent=False,
        candidates=[c['fine_observation_depth']for c in result['candidates']])))


if __name__=='__main__':main()

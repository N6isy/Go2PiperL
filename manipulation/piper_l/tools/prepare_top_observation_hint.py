#!/usr/bin/env python3
"""Compile a fresh coarse view hint; never authorizes descent or gripping."""
import argparse, json, sys, time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path[:0]=[str(ROOT),str(ROOT.parent/'src/d1_manipulation/python')]
from piper_l_task.top_observation import coarse_hint

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--observation',required=True,type=Path)
    p.add_argument('--output',required=True,type=Path)
    a=p.parse_args()
    sample=json.loads((a.observation/'sample.json').read_text())
    if not 0<=time.time()-sample['camera_stamp_s']<=300:
        raise ValueError('capture a new live observation before top-view planning')
    report=json.loads((a.observation/'analysis/report.json').read_text())
    metadata=json.loads((a.observation/'metadata.json').read_text())
    hint=coarse_hint(sample,report,metadata)
    hint['source_observation']=str(a.observation.resolve())
    with a.output.open('x') as f:json.dump(hint,f,indent=2)
    print(json.dumps(hint),flush=True)

if __name__=='__main__':main()

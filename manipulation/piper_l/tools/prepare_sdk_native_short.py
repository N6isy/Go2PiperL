#!/usr/bin/env python3
"""Bind native test requests BEFORE collision checking a newly generated plan."""
import argparse,hashlib,json,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from piper_l_task.sdk_native_short import requests,validate


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--manifest',type=Path,required=True)
    a=p.parse_args();path=a.manifest.resolve();path.relative_to(ROOT/'output')
    if path.with_suffix('.collision.json').exists():raise ValueError('do not alter an already collision-checked manifest')
    plan=json.loads(path.read_text());plan['commissioning_backend']='sdk_native_short';plan['native_short_requests']=requests(plan)
    for name in ('piper_l_task/sdk_native_short.py','piper_l_task/sdk_native_motion.py','piper_l_task/sdk_cartesian_guard.py','tools/prepare_sdk_native_short.py'):
        plan['source_hashes'][name]=hashlib.sha256((ROOT/name).read_bytes()).hexdigest()
    validate(plan);path.write_text(json.dumps(plan,indent=2)+'\n')
    print('Native short candidates bound; no hardware command sent')


if __name__=='__main__':main()

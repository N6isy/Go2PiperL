#!/usr/bin/env python3
"""Recompute frozen sensor validation. Never opens CAN, camera or an SDK."""
import argparse,json,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path[:0]=[str(ROOT),str(ROOT.parent/'src/d1_manipulation/python')]
from piper_l_task.height_calibration import read_profile
from piper_l_task.sensor_geometry import require_qualified


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--profile',type=Path,required=True)
    a=p.parse_args()
    try:
        result=require_qualified(read_profile(a.profile,ROOT),ROOT)
        print(json.dumps(result));return 0
    except (ValueError,KeyError,OSError) as e:
        print(json.dumps(dict(status='SENSOR_GEOMETRY_UNVERIFIED',reason=str(e),hardware_control_sent=False)));return 2


if __name__=='__main__':raise SystemExit(main())

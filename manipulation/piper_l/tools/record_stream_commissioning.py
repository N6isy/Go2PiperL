#!/usr/bin/env python3
"""Record a successful short-path test; NOT an all-workspace safety certificate."""
import argparse,hashlib,json,math,sys,time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from piper_l_task.trajectory_stream import validate_short_commissioning

from piper_l_task.stream_record import SOURCE_FILES as FILES


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--test-directory',required=True,type=Path);p.add_argument('--output',required=True,type=Path)
    a=p.parse_args()
    if a.output.exists():raise FileExistsError(a.output)
    manifest=a.test_directory/'short_stream.json';log=a.test_directory/'execute.jsonl'
    test_plan=json.loads(manifest.read_text())
    if test_plan.get('operation')=='D1_FRONT_FOLD_STREAM_QUALIFICATION':
        from piper_l_task.side_observation import validate_front_short
        validate_front_short(test_plan)
    else:validate_short_commissioning(test_plan)
    if not 0<=time.time()-test_plan['camera_stamp_s']<=1800:raise ValueError('short-test evidence older than30min')
    rows=[json.loads(v) for v in log.read_text().splitlines()]
    if any('FAILED' in r.get('phase','') or 'STOP' in r.get('phase','') for r in rows):raise ValueError('test contains a fault/stop')
    if not any(r.get('phase')=='TABLETOP_NO_CONTACT_HOVER_HELD' for r in rows):raise ValueError('no final hold evidence')
    initial=next(r['data'] for r in rows if r.get('phase')=='INITIAL_FRESH_STATE')
    samples=[r['data'] for r in rows if r.get('phase')=='trajectory_stream_feedback']
    if len(samples)<20:raise ValueError('insufficient measured stream samples')
    peaks=[max(abs(math.degrees(s['joints'][i]-initial['joints'][i])) for s in samples) for i in range(6)]
    if not (1.5<=peaks[1]<=2.3 and 1.5<=peaks[2]<=2.3 and .7<=peaks[4]<=1.3):
        raise ValueError('actual outbound motion not verified')
    speeds=[x['data'] for x in rows if x.get('phase')=='TRAJECTORY_SPEED_PROFILE']
    if len(speeds)!=1:raise ValueError('one actual logged speed profile required')
    from piper_l_task.motion_speed import VERSION
    speed=speeds[0]['sdk_percent']
    if speeds[0].get('version')!=VERSION or speed not in (1,5):raise ValueError('speed profile mismatch')
    record=dict(tested_speed_percent=speed,speed_profile_version=VERSION,speed_profile_sha256=hashlib.sha256((ROOT/'piper_l_task/motion_speed.py').read_bytes()).hexdigest(),kind='PIPER_L_SHORT_STREAM_COMMISSIONING_RECORD',scope='supervised no-contact hover only',
        created_wall_s=time.time(),tested_wall_s=test_plan['camera_stamp_s'],maximum_age_s=1800,boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip(),
        firmware=next(r['data'] for r in rows if r.get('phase')=='FIRMWARE_QUERY'),
        measured_peak_excursion_deg=peaks,log_path=str(log.resolve()),manifest_path=str(manifest.resolve()),
        source_hashes={name:hashlib.sha256((ROOT/name).read_bytes()).hexdigest() for name in FILES},
        log_sha256=hashlib.sha256(log.read_bytes()).hexdigest(),manifest_sha256=hashlib.sha256(manifest.read_bytes()).hexdigest(),
        full_grasp_authorized=False)
    a.output.write_text(json.dumps(record,indent=2)+'\n');print(json.dumps(record,ensure_ascii=False))


if __name__=='__main__':main()

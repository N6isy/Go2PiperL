"""Read-only readiness gate for the dashboard's single upstream camera owner."""
import argparse
import json
import math
import time
from urllib.request import urlopen


def front_ready(status):
    age=status.get('front_age_s')
    fps=status.get('front_fps')
    frames=status.get('front_recent_frames',0)
    span=status.get('front_recent_span_s',0.)
    gap=status.get('front_max_gap_s',math.inf)
    return (status.get('service')=='go2_task_dashboard' and status.get('read_only') is True
            and isinstance(age,(int,float)) and math.isfinite(age) and 0<=age<1
            and isinstance(fps,(int,float)) and math.isfinite(fps) and fps>=2
            and isinstance(frames,int) and frames>=6
            and isinstance(span,(int,float)) and math.isfinite(span) and span>=2
            and isinstance(gap,(int,float)) and math.isfinite(gap) and 0<=gap<=1
            and not status.get('errors',{}).get('front'))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--timeout',type=float,default=25.)
    args=parser.parse_args()
    if not math.isfinite(args.timeout) or args.timeout<=0:
        parser.error('timeout must be finite and positive')
    deadline=time.monotonic()+args.timeout
    ready_since=None; reason='no dashboard response'
    while time.monotonic()<deadline:
        try:
            with urlopen('http://127.0.0.1:8765/api/status',timeout=min(2.,max(.1,deadline-time.monotonic()))) as response:
                status=json.load(response)
            if front_ready(status):
                now=time.monotonic()
                if ready_since is None: ready_since=now
                if now-ready_since>=3.:
                    print('FRONT RGB-D READY: fresh frames continuously received through the dashboard relay',flush=True)
                    return 0
            else:
                ready_since=None
                reason=str(status.get('errors',{}).get('front') or 'front frames unavailable/stale')
        except (OSError,ValueError,TypeError) as error:
            ready_since=None; reason=str(error)
        time.sleep(.2)
    print('FRONT RGB-D NOT READY: '+reason+'; no task motion should start',flush=True)
    return 1


if __name__=='__main__':
    raise SystemExit(main())

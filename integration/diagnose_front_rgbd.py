#!/usr/bin/env python3
"""Read-only paired RGB-D sampling through the managed dashboard relay."""
import argparse
import json
import time
from datetime import datetime
from pathlib import Path

from network_rgbd_source import TcpRgbdSource


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=float, default=60)
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=5606)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    if not 0 < args.seconds <= 600:
        parser.error('seconds must be in (0, 600]')
    source = TcpRgbdSource(host=args.host, port=args.port, timeout_s=3, allow_relay=False)
    started = time.monotonic()
    last = None
    previous_stamp = None
    report_at = started
    report = {'started_at': datetime.now().isoformat(), 'endpoint': f'{args.host}:{args.port}',
              'motion_output': False, 'frames': 0, 'max_gap_s': 0., 'max_read_s': 0.,
              'nonincreasing_timestamps': 0, 'errors': []}
    try:
        source.start()
        while time.monotonic()-started < args.seconds:
            before = time.monotonic()
            frame = source.read()
            now = time.monotonic()
            report['max_read_s'] = max(report['max_read_s'], now-before)
            if last is not None:
                report['max_gap_s'] = max(report['max_gap_s'], now-last)
            if previous_stamp is not None and frame.timestamp_ms <= previous_stamp:
                report['nonincreasing_timestamps'] += 1
            last, previous_stamp = now, frame.timestamp_ms
            report['frames'] += 1
            if now-report_at >= 10:
                print(f"RGBD READ-ONLY frames={report['frames']} max_gap={report['max_gap_s']:.3f}s", flush=True)
                report_at = now
    except (ConnectionError, OSError, ValueError) as error:
        report['errors'].append(f'{type(error).__name__}: {error}')
    finally:
        source.stop()
    report['elapsed_s'] = time.monotonic()-started
    report['fps'] = report['frames']/report['elapsed_s']
    report['passed'] = (not report['errors'] and report['frames'] >= args.seconds*2
                        and report['max_gap_s'] <= 1 and not report['nonincreasing_timestamps'])
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n')
    print(json.dumps(report, ensure_ascii=False), flush=True)
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())

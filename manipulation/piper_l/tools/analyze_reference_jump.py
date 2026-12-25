#!/usr/bin/env python3
"""Analyze an existing JSONL; no hardware imports, sockets or control commands."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from piper_l_task.reference_replay import analyze_first_target


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('log', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    raw = args.log.read_bytes()
    result = analyze_first_target([json.loads(line) for line in raw.splitlines() if line.strip()])
    result.update(source=str(args.log), source_sha256=hashlib.sha256(raw).hexdigest())
    with args.output.open('x') as file:
        json.dump(result, file, ensure_ascii=False, indent=2, allow_nan=False)
        file.write('\n')
    print(json.dumps(dict(output=str(args.output), target_deg=result['target_from_local_can_echo_deg'],
        axes=[{k:a[k] for k in ('joint','controller_delta_deg','motor_delta_deg',
                               'event_after_first_command_ms')} for a in result['axes']],
        damped_stop_ms=result['damped_stop_after_command_ms']), ensure_ascii=False))


if __name__ == '__main__':
    main()

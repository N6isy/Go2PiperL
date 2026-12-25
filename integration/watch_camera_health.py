"""Fresh-frame lease shared by the read-only target watcher and Nav2 entry."""
import json
import math
import time
from pathlib import Path


def health_path(result_path):
    return Path(str(result_path) + '.health.json')


def publish_health(result_path, ready):
    path = health_path(result_path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix('.tmp')
    temporary.write_text(json.dumps({'ready': ready, 'monotonic': time.monotonic()}) + '\n')
    temporary.replace(path)


def camera_ready(result_path, maximum_age=2.0):
    try:
        record = json.loads(health_path(result_path).read_text())
        age = time.monotonic() - float(record['monotonic'])
        return record['ready'] is True and math.isfinite(age) and 0 <= age < maximum_age
    except (OSError, ValueError, TypeError, KeyError):
        return False


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument('result_path')
    parser.add_argument('--timeout', type=float, default=30)
    args = parser.parse_args()
    deadline = time.monotonic() + args.timeout
    while time.monotonic() < deadline:
        if camera_ready(args.result_path):
            print('TARGET WATCHER READY: actual fresh RGB-D received; navigation may start', flush=True)
            raise SystemExit(0)
        time.sleep(.1)
    raise SystemExit('Target watcher has no fresh RGB-D; navigation was not started')

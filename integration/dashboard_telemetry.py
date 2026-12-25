"""Best-effort, asynchronous presentation metadata; never part of control."""
import json
import os
import queue
import threading
import math
import numbers
from urllib.request import Request, urlopen


def clean(value):
    if isinstance(value, (str, bool)) or value is None:
        return value
    if isinstance(value, numbers.Real):
        return float(value) if math.isfinite(value) else None
    if isinstance(value, dict):
        return {k: clean(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [clean(v) for v in value]
    return None


class DashboardPublisher:
    def __init__(self):
        self.enabled = os.environ.get('GO2_TASK_DASHBOARD') == '1'
        self.queue = queue.Queue(maxsize=1)
        if self.enabled:
            threading.Thread(target=self._worker, daemon=True).start()

    def publish(self, record):
        if not self.enabled:
            return
        try:
            data = json.dumps(clean(record), allow_nan=False).encode()
            try:
                self.queue.get_nowait()
            except queue.Empty:
                pass
            self.queue.put_nowait(data)
        except (ValueError, TypeError, queue.Full):
            pass  # A display issue must not block or stop control.

    def _worker(self):
        while True:
            data = self.queue.get()
            try:
                request = Request('http://127.0.0.1:8765/api/perception', data=data,
                                  headers={'Content-Type': 'application/json'})
                with urlopen(request, timeout=.25):
                    pass
            except Exception:
                pass


def publish_task_stage(stage):
    """Bounded, display-only stage event, tied to this mission's start key."""
    from pathlib import Path
    try:
        paths = list((Path(__file__).parent/'output'/'three_object_mission').glob('*/mission_state.json'))
        if not paths:
            return
        mission = json.loads(max(paths, key=lambda p: p.stat().st_mtime).read_text())
        record = {'kind': 'task_stage', 'stage': stage,
                  'mission_started_at': mission.get('started_at'),
                  'cycle_started_at': mission.get('cycle_started_at')}
        request = Request('http://127.0.0.1:8765/api/perception',
                          data=json.dumps(record).encode(),
                          headers={'Content-Type': 'application/json'})
        with urlopen(request, timeout=.25):
            pass
    except (OSError, ValueError):
        pass  # Page availability never gates robot control.


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument('--stage', required=True,
                        choices=('pickup', 'return', 'align', 'place'))
    publish_task_stage(parser.parse_args().stage)

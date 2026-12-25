import json
import tempfile
import time
import unittest
from pathlib import Path
from integration.watch_camera_health import camera_ready, health_path, publish_health


class WatchHealthTests(unittest.TestCase):
    def test_fresh_ready_disconnect_and_missing(self):
        with tempfile.TemporaryDirectory() as root:
            path = Path(root) / 'target.json'
            self.assertFalse(camera_ready(path))
            publish_health(path, True)
            self.assertTrue(camera_ready(path))
            publish_health(path, False)
            self.assertFalse(camera_ready(path))

    def test_stale_future_and_corrupt_lease_are_not_ready(self):
        with tempfile.TemporaryDirectory() as root:
            path = Path(root) / 'target.json'
            for stamp in (time.monotonic()-10, time.monotonic()+10, float('nan')):
                health_path(path).write_text(json.dumps({'ready': True, 'monotonic': stamp}))
                self.assertFalse(camera_ready(path))
            health_path(path).write_text('broken')
            self.assertFalse(camera_ready(path))

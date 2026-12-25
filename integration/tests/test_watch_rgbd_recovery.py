import unittest
from integration.watch_rgbd_recovery import read_observation_frame


class RecoveryTests(unittest.TestCase):
    def test_partial_read_reconnects_without_reusing_packet(self):
        class Source:
            calls = 0
            stopped = 0
            def start(self): pass
            def read(self):
                self.calls += 1
                if self.calls == 1:
                    raise ConnectionError('partial frame')
                return 'fresh paired frame'
            def stop(self): self.stopped += 1
        source = Source()
        errors = []
        frame = read_observation_frame(source, errors.append,
            watch_deadline=float('inf'), sleep=lambda _: None)
        self.assertEqual(frame, 'fresh paired frame')
        self.assertEqual(source.stopped, 1)
        self.assertEqual(len(errors), 1)

    def test_unavailable_camera_has_bounded_retries(self):
        now = [0.]
        class Source:
            def start(self): raise OSError('refused')
            def stop(self): pass
        def sleep(dt): now[0] += dt
        with self.assertRaisesRegex(ConnectionError, 'budget exhausted'):
            read_observation_frame(Source(), lambda _: None,
                watch_deadline=1., recovery_seconds=15,
                clock=lambda: now[0], sleep=sleep)
        self.assertLess(now[0], 1.3)

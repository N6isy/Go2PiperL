"""Bounded reconnection for observation only; never used by motion servo."""
import time


def read_observation_frame(source, on_disconnect, *, watch_deadline,
                           recovery_seconds=15, clock=time.monotonic, sleep=time.sleep):
    deadline = min(watch_deadline, clock() + recovery_seconds)
    while clock() < deadline:
        try:
            source.start()
            return source.read()
        except (ConnectionError, OSError) as error:
            on_disconnect(error)
            source.stop()  # A partially read packet cannot be resumed.
            sleep(.2)
    raise ConnectionError('Target watcher RGB-D recovery budget exhausted')

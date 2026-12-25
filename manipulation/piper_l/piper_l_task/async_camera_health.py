
"""Asynchronous camera freshness observation. No actuator control."""
import json
import math
import threading
import time
import urllib.request


class AsyncCameraHealth:
    def __init__(self, url="http://127.0.0.1:8766/api/status",
                 max_age_s=0.45):
        self.url = url
        self.max_age_s = max_age_s
        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        self.capture_at = None
        self.error = "尚未获取有效相机状态"
        self.poll_error = None
        self.thread = threading.Thread(
            target=self._poll, daemon=True
        )

    def start(self):
        self.thread.start()

    def _poll(self):
        while not self.stop_event.is_set():
            request_at = time.monotonic()
            transient_failure = False
            try:
                with urllib.request.urlopen(
                    self.url, timeout=0.25
                ) as response:
                    status = json.load(response)

                age = status.get("frame_age_s")
                if (status.get("error") is not None
                    or not isinstance(age, (int, float))
                    or not math.isfinite(age)
                    or age < 0):
                    with self.lock:
                        self.capture_at = None
                        self.error = repr(status.get("error"))
                        self.poll_error = None
                else:
                    with self.lock:
                        # Conservative estimate: request began no later
                        # than the moment the server measured frame age.
                        self.capture_at = request_at - age
                        self.error = None
                        self.poll_error = None

            except Exception as exc:
                transient_failure = True
                with self.lock:
                    self.poll_error = type(exc).__name__ + ": " + str(exc)
                # A transient HTTP failure cannot renew freshness.
                # The previous capture expires by monotonic time.

            self.stop_event.wait(0.015 if transient_failure else 0.05)

    def ready(self):
        with self.lock:
            capture_at = self.capture_at
            error = self.error
            poll_error = self.poll_error

        age = (
            None if capture_at is None
            else time.monotonic() - capture_at
        )
        ok = (
            self.thread.is_alive()
            and error is None
            and age is not None
            and 0 <= age < self.max_age_s
        )
        return ok, {
            "estimated_frame_age_s": age,
            "last_error": error or poll_error,
            "maximum_age_s": self.max_age_s,
        }

    def wait_ready(self, seconds=2.0):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            if self.ready()[0]:
                return True
            time.sleep(0.025)
        return False

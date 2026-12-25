"""Bounded, single-flight inference; late results never escape to ROS."""
from concurrent.futures import Future, TimeoutError as FutureTimeout
import threading
import math


class InferenceBudget:
    def __init__(self, timeout_s):
        if not math.isfinite(timeout_s) or timeout_s <= 0:
            raise ValueError("inference timeout must be positive")
        self.timeout_s = float(timeout_s)
        self._busy = threading.Lock()

    def run(self, operation):
        if not self._busy.acquire(blocking=False):
            raise TimeoutError("previous wrist inference is still running; no second inference started")
        result = Future()

        def work():
            try:
                result.set_result(operation())
            except BaseException as error:
                result.set_exception(error)
            finally:
                self._busy.release()

        threading.Thread(target=work, daemon=True, name="wrist-inference").start()
        try:
            return result.result(timeout=self.timeout_s)
        except FutureTimeout as error:
            raise TimeoutError(
                f"wrist inference exceeded {self.timeout_s:.1f} s; late result discarded"
            ) from error

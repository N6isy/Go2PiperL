import importlib.util
from pathlib import Path
import threading

import pytest

SPEC = importlib.util.spec_from_file_location(
    "inference_budget", Path(__file__).parents[1] / "python" /
    "d1_perception_adapter" / "inference_budget.py")
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)
InferenceBudget = MODULE.InferenceBudget


def test_success_and_model_error_are_forwarded():
    runner = InferenceBudget(1)
    assert runner.run(lambda: ["zucchini"]) == ["zucchini"]
    with pytest.raises(ValueError, match="bad frame"):
        runner.run(lambda: (_ for _ in ()).throw(ValueError("bad frame")))
    assert runner.run(lambda: 42) == 42


def test_timeout_discards_late_result_and_rejects_overlapping_inference():
    runner = InferenceBudget(.02)
    release = threading.Event()
    ended = threading.Event()

    def slow():
        release.wait(1)
        ended.set()
        return "late detection"

    try:
        with pytest.raises(TimeoutError, match="late result discarded"):
            runner.run(slow)
        with pytest.raises(TimeoutError, match="no second inference"):
            runner.run(lambda: pytest.fail("must not launch"))
    finally:
        release.set()
    assert ended.wait(1)
    # Worker releases its single-flight lock after publishing the private result.
    assert runner._busy.acquire(timeout=1)
    runner._busy.release()
    assert runner.run(lambda: "fresh") == "fresh"


def test_adapter_warms_up_before_advertising_and_budgets_every_runtime_call():
    source = (Path(__file__).parents[1] / "scripts" / "detect_target_server.py").read_text()
    assert source.index("warmup_started =") < source.index("self._service =")
    assert source.count("self._runtime.process(") == 1
    assert "lambda: self._runtime.process" in source
    assert '"inference_image_size", 640' in source


def test_invalid_budget():
    with pytest.raises(ValueError):
        InferenceBudget(0)

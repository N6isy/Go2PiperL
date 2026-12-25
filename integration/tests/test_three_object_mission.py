import json
from pathlib import Path

import pytest

from integration.pickup_watch_policy import MISSION_CLASSES, MissionTargetConfirmation
from integration.three_object_mission import MissionLedger, atomic_json, run_mission


def detection(class_name, distance=0.8):
    return {"class_name": class_name, "accepted": True, "status": "depth_verified",
            "confidence": 0.9, "distance_m": distance}


def result(class_name, outcome="safe_empty_fallback"):
    return {"class_name": class_name, "pickup_outcome": outcome,
            "return_complete": True, "dock_complete": True,
            "drop_complete": True, "empty_stowed_verified": True}


def test_confirmation_uses_distinct_frames_and_retains_first_candidate():
    confirmation = MissionTargetConfirmation(MISSION_CLASSES)
    assert confirmation.observe([detection("bowl")], 1) is None
    assert confirmation.observe([detection("bowl")], 1) is None
    assert confirmation.count == 1
    both = [detection("yellow_cube", 0.5), detection("bowl")]
    assert confirmation.observe(both, 2) is None
    assert confirmation.observe(both, 3) == "bowl"


def test_confirmation_restarts_when_candidate_disappears():
    confirmation = MissionTargetConfirmation(frozenset({"zucchini"}))
    assert confirmation.observe([detection("bowl")], 1) is None
    assert confirmation.observe([detection("zucchini")], 2) is None
    assert confirmation.observe([], 3) is None
    for stamp in (4, 5):
        assert confirmation.observe([detection("zucchini")], stamp) is None
    assert confirmation.observe([detection("zucchini")], 6) == "zucchini"


def test_select_keeps_discovery_in_round_clock(tmp_path):
    ledger = MissionLedger(tmp_path / 'state.json')
    ledger.state['cycle_started_at'] = '2026-10-13T10:00:00'
    ledger.select('bowl')
    assert ledger.state['cycle_started_at'] == '2026-10-13T10:00:00'


@pytest.mark.parametrize("missing", ["return_complete", "dock_complete", "drop_complete", "empty_stowed_verified"])
def test_ledger_does_not_count_incomplete_cycle(tmp_path, missing):
    ledger = MissionLedger(tmp_path / "state.json")
    ledger.select("bowl")
    incomplete = result("bowl")
    incomplete[missing] = False
    with pytest.raises(ValueError):
        ledger.complete(incomplete)
    assert ledger.state["completed"] == []
    assert "bowl" in ledger.state["remaining"]


def test_ledger_rejects_wrong_class_unknown_outcome_and_repeat(tmp_path):
    ledger = MissionLedger(tmp_path / "state.json")
    ledger.select("bowl")
    for invalid in (result("yellow_cube"), result("bowl", "controller_fault")):
        with pytest.raises(ValueError):
            ledger.complete(invalid)
    ledger.complete(result("bowl"))
    with pytest.raises(ValueError):
        ledger.select("bowl")
    with pytest.raises(ValueError):
        MissionLedger(tmp_path / "state.json")


class FakeSupervisor:
    def __init__(self, directory, order, fail_cycle=None):
        self.directory = Path("/fake/integration")
        self.output = directory
        self.order = order
        self.calls = []
        self.fail_cycle = fail_cycle

    def ensure_localization(self):
        self.calls.append("localization")

    def run(self, args):
        self.calls.append(args)
        if "--discover-mission-target" in args:
            remaining = args[args.index("--remaining-classes") + 1].split(",")
            chosen = next(class_name for class_name in self.order if class_name in remaining)
            atomic_json(Path(args[args.index("--watch-result-file") + 1]),
                        {"class_name": chosen, "motion_output": False, "confirmed_frames": 3})
        else:
            chosen = args[args.index("--target-class") + 1]
            if chosen == self.fail_cycle:
                raise RuntimeError("controller fault")
            assert "--stop-at-basket" in args
            atomic_json(Path(args[args.index("--result-file") + 1]),
                        result(chosen, "held" if chosen == "zucchini" else "safe_empty_fallback"))


def test_three_classes_once_in_discovery_order_and_stop_at_basket(tmp_path):
    ledger = MissionLedger(tmp_path / "state.json")
    supervisor = FakeSupervisor(tmp_path, ["bowl", "zucchini", "yellow_cube"])
    run_mission(supervisor, ledger)
    assert ledger.state["completed"] == ["bowl", "zucchini", "yellow_cube"]
    assert ledger.state["remaining"] == []
    assert ledger.state["status"] == "complete"
    assert ledger.state["final_stop"] == "basket"
    assert len(supervisor.calls) == 7  # one localization + three discoveries + three cycles
    discoveries = [call for call in supervisor.calls if isinstance(call,list)
                   and '--discover-mission-target' in call]
    assert all('--direct-patrol-entry' not in call for call in discoveries)
    cycles = [call for call in supervisor.calls if isinstance(call,list)
              and '--execute-mvp-cycle' in call]
    assert all('--direct-patrol-entry' not in call for call in cycles)
    assert json.loads(ledger.path.read_text())["completed"] == ledger.state["completed"]


def test_fault_stops_without_retry_or_counting(tmp_path):
    ledger = MissionLedger(tmp_path / "state.json")
    supervisor = FakeSupervisor(tmp_path, ["bowl", "zucchini", "yellow_cube"], "zucchini")
    with pytest.raises(RuntimeError):
        run_mission(supervisor, ledger)
    ledger.stopped("controller fault")
    assert ledger.state["completed"] == ["bowl"]
    assert ledger.state["current_class"] == "zucchini"
    assert ledger.state["status"] == "stopped"

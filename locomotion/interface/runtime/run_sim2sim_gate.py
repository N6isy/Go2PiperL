#!/usr/bin/env python3
"""Run the required MuJoCo scenarios and write the real-robot safety gate."""

from __future__ import annotations

import argparse
from dataclasses import asdict
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import sys
import time


PROJECT_ROOT = Path(__file__).resolve().parent
LOCAL_DEPENDENCIES = PROJECT_ROOT / ".python_deps"
if LOCAL_DEPENDENCIES.is_dir():
    sys.path.insert(0, str(LOCAL_DEPENDENCIES))

from sim2real.contract import POLICY_CONTRACT  # noqa: E402
from sim2real.mujoco_runner import (  # noqa: E402
    UNITREE_MUJOCO_COMMIT,
    MujocoValidationConfig,
    run_mujoco_validation,
)
from sim2real.runner import SIM2SIM_GATE_INPUT_FILES  # noqa: E402
from run_go2_policy import (  # noqa: E402
    SCRIPTED_FORWARD_SECONDS,
    SCRIPTED_FORWARD_VX,
    SCRIPTED_STAND_SECONDS,
    SCRIPTED_STOP_SECONDS,
    SCRIPTED_YAW_SECONDS,
    SCRIPTED_YAW_WZ,
)


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _latest_matching_real_log() -> Path | None:
    """Return only a real log produced by the policy currently under test."""
    for log_path in sorted((PROJECT_ROOT / "logs").glob("go2_*.csv"), reverse=True):
        metadata_path = log_path.with_suffix(".meta.json")
        if not metadata_path.is_file():
            continue
        try:
            metadata = json.loads(metadata_path.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError):
            continue
        if metadata.get("policy_model_sha256") == POLICY_CONTRACT.model_sha256:
            return log_path
    return None


def _parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="执行 Go2 站立/前进/转向 Sim2Sim 实机门禁。"
    )
    parser.add_argument(
        "--include-lateral",
        action="store_true",
        help="额外把横移加入阻断门禁；默认不要求横移能力。",
    )
    return parser.parse_args()


def main() -> int:
    args = _parse_args()
    scene = (
        PROJECT_ROOT
        / "vendor"
        / "unitree_mujoco"
        / "unitree_robots"
        / "go2"
        / "scene.xml"
    )
    scenarios = [
        ("training_reset", "training", "stand", 5.0),
        ("training_reset", "training", "forward", 10.0),
        ("training_reset", "training", "yaw", 10.0),
        ("official_home", "deployment", "stand", 5.0),
        ("official_home", "deployment", "forward", 10.0),
        ("official_home", "deployment", "yaw", 10.0),
        (
            "official_home",
            "deployment",
            "harness_script",
            SCRIPTED_STAND_SECONDS
            + SCRIPTED_FORWARD_SECONDS
            + SCRIPTED_YAW_SECONDS
            + SCRIPTED_STOP_SECONDS,
        ),
    ]
    if args.include_lateral:
        scenarios.insert(2, ("training_reset", "training", "lateral", 10.0))
        scenarios.insert(6, ("official_home", "deployment", "lateral", 10.0))
    reports = []
    replay_log = _latest_matching_real_log()
    for scenario_index, (initial_state, pipeline, profile, duration) in enumerate(scenarios):
        print(f"[gate] {initial_state}/{pipeline}/{profile} ...", flush=True)
        report = run_mujoco_validation(
            MujocoValidationConfig(
                project_root=PROJECT_ROOT,
                scene_path=scene,
                duration_s=duration,
                command_profile=profile,
                initial_state=initial_state,
                action_pipeline=pipeline,
                headless=True,
                scripted_stand_s=SCRIPTED_STAND_SECONDS,
                scripted_forward_s=SCRIPTED_FORWARD_SECONDS,
                scripted_yaw_s=SCRIPTED_YAW_SECONDS,
                scripted_stop_s=SCRIPTED_STOP_SECONDS,
                scripted_forward_vx=SCRIPTED_FORWARD_VX,
                scripted_yaw_wz=SCRIPTED_YAW_WZ,
            ),
            replay_log_path=replay_log if scenario_index == 0 else None,
        )
        reports.append(asdict(report))
        print(f"[gate] {report.result}: {report.failures}", flush=True)

    functional_pass = all(report["safety_pass"] for report in reports)
    fidelity_pass = all(report["deployment_fidelity_pass"] for report in reports)
    passed = functional_pass and fidelity_pass
    gate = {
        "schema_version": 1,
        "result": "PASS" if passed else "FAIL",
        "functional_result": "PASS" if functional_pass else "FAIL",
        "deployment_fidelity_result": "PASS" if fidelity_pass else "FAIL",
        "capability_scope": (
            ["stand", "forward", "yaw", "stop"]
            if not args.include_lateral
            else ["stand", "forward", "lateral", "yaw", "stop"]
        ),
        "generated_unix_s": time.time(),
        "generated_utc": datetime.now(timezone.utc).isoformat(),
        "policy_model_sha256": POLICY_CONTRACT.model_sha256,
        "unitree_mujoco_commit": UNITREE_MUJOCO_COMMIT,
        "real_log_replay": reports[0]["replay"],
        "deployment_file_sha256": {
            name: _sha256(PROJECT_ROOT / name) for name in SIM2SIM_GATE_INPUT_FILES
        },
        "scenario_results": [
            {
                "initial_state": report["metadata"]["config"]["initial_state"],
                "pipeline": report["metadata"]["config"]["action_pipeline"],
                "profile": report["metadata"]["config"]["command_profile"],
                "result": report["result"],
                "failures": report["failures"],
                "warnings": report["warnings"],
                "metrics": report["metrics"],
                "report_json": report["report_json"],
            }
            for report in reports
        ],
    }
    output = PROJECT_ROOT / "logs" / "sim2sim_gate_latest.json"
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(gate, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"\nSim2Sim gate: {gate['result']}")
    print(f"报告: {output}")
    return 0 if passed else 2


if __name__ == "__main__":
    raise SystemExit(main())

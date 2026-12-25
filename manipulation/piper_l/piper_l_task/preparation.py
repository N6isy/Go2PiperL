"""One-command offline acceptance and arrival-data tools; no live executor."""
from __future__ import annotations

import argparse
from datetime import datetime, timezone
import hashlib
import importlib.util
import importlib.metadata
import json
from pathlib import Path
import subprocess
import sys

from .calibration import solve_request
from .execution_checks import validate_trajectory
from .readiness import hardware_blockers
from .rgbd_record import backproject_record

ROOT = Path(__file__).parents[1]


def asset_inventory():
    manifest = json.loads((ROOT/"vendor/SOURCES.json").read_text())
    mismatches = [name for name, checksum in manifest["sha256"].items()
                  if hashlib.sha256((ROOT/"vendor"/name).read_bytes()).hexdigest() != checksum]
    meshes = {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest()
              for p in sorted((ROOT/"vendor/assets").rglob("*.stl"))}
    if mismatches or len(meshes) != 11:
        raise ValueError("model inventory incomplete or changed: "+str(mismatches))
    return {"pinned_xml_hashes_verified": True,
            "mesh_hashes_snapshot_not_upstream_verification": meshes,
            "model_commit": manifest["model_commit"], "ros_commit": manifest["ros_commit"]}


def selfcheck(physics):
    inventory = asset_inventory()
    cmd = [sys.executable, "-m", "pytest", "-q", "tests"]
    if not physics:
        cmd += ["--ignore=tests/test_physics.py"]
    if physics and importlib.util.find_spec("mujoco") is None:
        raise ValueError("--physics requested but MuJoCo unavailable in active Python")
    run = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True, timeout=240)
    return {"schema_version": 1, "created_utc": datetime.now(timezone.utc).isoformat(),
            "python": sys.executable, "offline_checks_passed": run.returncode == 0,
            "dependency_versions": {name: importlib.metadata.version(name)
                                    for name in ("numpy", "scipy", "pytest")},
            "pytest_returncode": run.returncode, "pytest_output": run.stdout+run.stderr,
            "physics_requested": physics, "hardware_ready": False,
            "hardware_blockers": hardware_blockers(json.loads((ROOT/"config/task.json").read_text())),
            "inventory": inventory}


def main(argv=None):
    p = argparse.ArgumentParser(description="PiPER-L offline preparation; no robot commands")
    p.add_argument("command", choices=("selfcheck", "calibrate", "trajectory", "rgbd"))
    p.add_argument("--input", type=Path)
    p.add_argument("--record", type=Path)
    p.add_argument("--pixel", type=int, nargs=2)
    p.add_argument("--physics", action="store_true")
    p.add_argument("--output", type=Path, help="new report file; refuses overwrite; never edits task config")
    args = p.parse_args(argv)
    try:
        if args.output and args.output.exists():
            raise ValueError("output already exists; use a new report path")
        if args.command == "selfcheck":
            report = selfcheck(args.physics)
        else:
            if args.input is None:
                raise ValueError("--input JSON required")
            request = json.loads(args.input.read_text())
            if args.command == "calibrate":
                report = solve_request(request)
            elif args.command == "trajectory":
                report = validate_trajectory(request)
            else:
                if args.record is None or args.pixel is None:
                    raise ValueError("rgbd requires --record NPZ and --pixel U V")
                report = backproject_record(args.record, request, args.pixel)
        content = json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False)
        if args.output:
            args.output.parent.mkdir(parents=True, exist_ok=True)
            with args.output.open("x") as stream:
                stream.write(content+"\n")
        print(content)
        return 0 if report.get("offline_checks_passed", report.get("residual_pass", True)) else 1
    except Exception as exc:
        print("OFFLINE PREPARATION FAILED: "+str(exc), file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())

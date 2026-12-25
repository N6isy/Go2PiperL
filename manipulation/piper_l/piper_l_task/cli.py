from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
import numpy as np

from .geometry import xyz_rpy
from .model import PiperLModel
from .readiness import hardware_blockers
from .strategies import ObjectGeometry
from .workflow import MockBackend, TaskRunner

ROOT = Path(__file__).parents[1]


def main(argv=None):
    parser = argparse.ArgumentParser(description="PiPER-L offline migration; no hardware execution")
    parser.add_argument("command", choices=("demo", "readiness", "kinematics", "moveit-plan"))
    parser.add_argument("--config", type=Path, default=ROOT/"config/task.json")
    parser.add_argument("--scene", type=Path, default=ROOT/"examples/three_objects.json")
    parser.add_argument("--request", type=Path)
    parser.add_argument("--target-class", choices=("yellow_cube", "zucchini", "bowl"))
    parser.add_argument("--candidate-index", type=int, default=0)
    parser.add_argument("--include-trajectories", action="store_true",
                        help="include offline path points for isolated visualization")
    parser.add_argument("--include-release", action="store_true",
                        help="include synthetic front release pose, not a measured basket")
    parser.add_argument("--miss-class", choices=("yellow_cube", "zucchini", "bowl"))
    parser.add_argument("--fault-phase", choices=("plan", "pregrasp", "descend", "lift", "carry",
                                                 "release_approach", "stow", "gripper", "stand_return_dock"))
    args = parser.parse_args(argv)
    try:
        if args.command == "readiness":
            blockers = hardware_blockers(json.loads(args.config.read_text()))
            print(json.dumps({"hardware_ready": False, "blockers": blockers}, ensure_ascii=False, indent=2))
            return 2
        if args.command == "kinematics":
            # Explicit SYNTHETIC TCP for a numerical FK->IK roundtrip, not a
            # measured fingertip offset or a proposed STOWED command.
            model = PiperLModel(flange_from_tcp=xyz_rpy([0, 0, .20], [0, 0, 0]))
            q = np.radians([15., 60., -80., 20., 30., -15.])
            target = model.fk(q)
            result = model.ik(target, q+np.radians([1., -1., 1., -1., 1., -1.]), attempts=2)
            print(json.dumps({"mode": "NUMERICAL_FK_IK_ONLY", "tcp_offset_is_synthetic": True,
                "collision_checked": False, "joints_rad": result.joints_rad,
                "position_error_m": result.position_error_m,
                "rotation_error_rad": result.rotation_error_rad}, indent=2))
            return 0
        if args.command == "moveit-plan":
            if (args.request is None) == (args.target_class is None):
                parser.error("moveit-plan requires exactly one of --request JSON or --target-class")
            from .ros_plan_only import plan_request
            request = args.request
            if args.target_class:
                scene = json.loads(args.scene.read_text())
                if scene.get("synthetic") is not True:
                    raise ValueError("class planning uses explicitly synthetic fixture only")
                obj = next(ObjectGeometry(**o) for o in scene["discovery_order"]
                           if o["class_name"] == args.target_class)
                from .offline_scene import pickup_request
                if args.candidate_index < 0:
                    raise ValueError("candidate index must be nonnegative")
                request = pickup_request(obj, args.candidate_index,
                                         scene['release_pose'] if args.include_release else None)
            if args.include_trajectories:
                if not isinstance(request, dict):
                    request = json.loads(request.read_text())
                request["include_trajectories"] = True
            print(json.dumps(plan_request(request), indent=2))
            return 0
        scene = json.loads(args.scene.read_text())
        if scene.get("synthetic") is not True:
            raise ValueError("offline demo requires explicitly synthetic fixture")
        objects = [ObjectGeometry(**obj) for obj in scene["discovery_order"]]
        backend = MockBackend(miss_class=args.miss_class, fault_phase=args.fault_phase)
        runner = TaskRunner(backend)
        try:
            report = runner.three_cycles(objects, np.asarray(scene["release_pose"]))
        except Exception:
            print(json.dumps({"status": "stopped", "events": backend.events}, ensure_ascii=False, indent=2))
            raise
        report["events"] = backend.events
        print(json.dumps(report, ensure_ascii=False, indent=2))
        return 0
    except Exception as exc:
        print(f"PiPER-L stopped: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())

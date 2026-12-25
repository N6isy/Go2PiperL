#!/usr/bin/env python3
"""Three-class supervisor; ROS/Sport motion belongs only to existing executors.

The ledger never converts a hardware fault into a successful empty pickup.
Interrupted runs are recorded, not automatically resumed.
"""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from datetime import datetime

if __package__:
    from .pickup_watch_policy import MISSION_CLASSES
else:
    from pickup_watch_policy import MISSION_CLASSES


def atomic_json(path: Path, value: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(value, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    temporary.replace(path)


class MissionLedger:
    def __init__(self, path: Path, base_only: bool = False, fixed_wrist_demo: bool = False):
        if path.exists():
            raise ValueError("mission ledger already exists; do not blindly resume")
        self.path = path
        self.base_only = base_only
        self.fixed_wrist_demo = fixed_wrist_demo
        self.state = {"schema_version": 1, "status": "starting", "current_class": None,
                      "remaining": sorted(MISSION_CLASSES), "completed": [], "cycles": [],
                      "final_stop": "basket", "started_at": datetime.now().isoformat()}
        self.state["mode"] = "base_only_fixed_arm" if base_only else "normal_arm"
        if fixed_wrist_demo:
            self.state["mode"] = "fixed_wrist_empty_demo"
        self.save()

    def save(self):
        atomic_json(self.path, self.state)

    def select(self, class_name: str):
        if self.state["current_class"] or class_name not in self.state["remaining"]:
            raise ValueError("duplicate or invalid mission target")
        self.state.update(current_class=class_name, status="pickup_return_drop")
        self.state.setdefault('cycle_started_at', datetime.now().isoformat())
        self.save()

    def complete(self, result: dict):
        if self.fixed_wrist_demo:
            if (result.get("class_name") != self.state["current_class"]
                    or result.get("pickup_outcome") != "simulated_fixed_wrist"
                    or any(result.get(k) is not True for k in
                           ("return_complete", "dock_complete", "drop_simulated",
                            "pickup_gesture_verified", "drop_gesture_verified", "empty_fold_verified"))
                    or result.get("gripper_actions_sent") is not False):
                raise ValueError("fixed-wrist demo lacks verified empty gesture roundtrips")
            if result.get("arm_commands_sent") is not True:
                raise ValueError("fixed-wrist demo must distinguish gestures from base-only simulation")
        elif self.base_only:
            if (result.get("class_name") != self.state["current_class"]
                    or result.get("pickup_outcome") != "skipped_fixed_arm"
                    or result.get("arm_commands_sent") is not False
                    or any(result.get(k) is not True for k in
                           ("return_complete", "dock_complete", "drop_simulated", "fixed_arm_secured"))):
                raise ValueError("base-only cycle lacks verified docking/simulation result")
        else:
            self._validate_normal_result(result)
        class_name = self.state["current_class"]
        self.state["remaining"].remove(class_name)
        self.state["completed"].append(class_name)
        self.state["cycles"].append(result)
        self.state.update(current_class=None, status="complete" if not self.state["remaining"] else "discover")
        if not self.state['remaining']:
            self.state['finished_at'] = datetime.now().isoformat()
        self.save()

    def _validate_normal_result(self, result: dict):
        if (not self.state["current_class"] or result.get("class_name") != self.state["current_class"]
                or result.get("pickup_outcome") not in ("held", "safe_empty_fallback")
                or any(result.get(key) is not True for key in
                       ("return_complete", "dock_complete", "drop_complete", "empty_stowed_verified"))):
            raise ValueError("cycle lacks verified return/drop/empty-STOWED postconditions")

    def stopped(self, reason: str):
        self.state.update(status="stopped", stop_reason=reason, finished_at=datetime.now().isoformat())
        self.save()


class Supervisor:
    def __init__(self, directory: Path, output: Path, board_host: str, board_manager: str):
        self.directory, self.output = directory, output
        self.board_host, self.board_manager = board_host, board_manager
        self.child = None
        self.localization = None
        self.localization_log = None

    @staticmethod
    def stop(process):
        if process is None or process.poll() is not None:
            return
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=30)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGTERM)
            process.wait(timeout=10)

    def run(self, args: list[str]):
        self.child = subprocess.Popen(args, cwd=self.directory, start_new_session=True)
        status = self.child.wait()
        self.child = None
        if status != 0:
            raise RuntimeError(f"stage exited with status {status}: {args[0]}")

    def ensure_localization(self):
        # Never start a second localization chain over a running one.
        nodes = subprocess.run(["ros2", "node", "list", "--no-daemon"],
                               capture_output=True, text=True, timeout=20, check=True).stdout
        if nodes.splitlines().count("/slam_toolbox") > 1:
            raise RuntimeError("duplicate localization nodes; stop the old localization before starting")
        if "/slam_toolbox" not in nodes.splitlines():
            self.localization_log = (self.output / "localization.log").open("w")
            self.localization = subprocess.Popen(
                ["ros2", "launch", str(self.directory / "front_basket_localization.launch.py"),
                 "use_fixed_start:=true", "use_rviz:=true"],
                stdout=self.localization_log, stderr=subprocess.STDOUT, start_new_session=True)
        result = subprocess.run([sys.executable, str(self.directory / "check_return_localization.py"),
                                 "--timeout", "75", "--stable-seconds", "3", "--fixed-start"],
                                timeout=85)
        if result.returncode == 0 and (self.localization is None or self.localization.poll() is None):
            return
        raise RuntimeError("fixed-start localization unavailable; no mission motion started")

    def cleanup(self):
        try:
            self.stop(self.child)
            self.child = None
        finally:
            # Never stop D1 automatically; it may still be holding a payload.
            try:
                subprocess.run(["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=5",
                                self.board_host, self.board_manager, "stop-streamer"], timeout=30)
            except (subprocess.TimeoutExpired, OSError) as error:
                print(f"WARNING: streamer cleanup failed: {error}", file=sys.stderr)
            finally:
                self.stop(self.localization)
                if self.localization_log:
                    self.localization_log.close()


def run_mission(supervisor: Supervisor, ledger: MissionLedger):
    supervisor.ensure_localization()
    mode_args = (["--fixed-wrist-demo"] if ledger.fixed_wrist_demo else
                 ["--base-only-fixed-arm"] if ledger.base_only else [])
    while ledger.state["remaining"]:
        cycle = len(ledger.state["completed"]) + 1
        cycle_started = datetime.now().isoformat()
        ledger.state.update(status="discover", stage_started_at=cycle_started,
                            cycle_started_at=cycle_started)
        ledger.save()
        target_file = supervisor.output / f"cycle_{cycle}_target.json"
        discovery_started = time.monotonic()
        supervisor.run([str(supervisor.directory / "run_integrated_real_task.sh"),
                        "--discover-mission-target", "--confirm", "SUPERVISED_THREE_OBJECT_MISSION",
                        "--remaining-classes", ",".join(ledger.state["remaining"]),
                        "--watch-result-file", str(target_file), "--keep-streamer", *mode_args])
        target = json.loads(target_file.read_text())
        discovery_duration = round(time.monotonic()-discovery_started, 3)
        if target.get("motion_output") is not False or target.get("confirmed_frames", 0) < 3:
            raise ValueError("invalid target-watch result")
        ledger.select(target["class_name"])
        started = time.monotonic()
        cycle_file = supervisor.output / f"cycle_{cycle}_result.json"
        supervisor.run([str(supervisor.directory / "run_integrated_real_task.sh"),
                        "--execute-mvp-cycle", "--confirm", "SUPERVISED_MVP_CYCLE",
                        "--target-class", target["class_name"], "--stop-at-basket",
                        "--result-file", str(cycle_file), "--keep-streamer", *mode_args])
        result = json.loads(cycle_file.read_text())
        result["cycle_duration_s"] = round(time.monotonic() - started, 3)
        result["discovery_duration_s"] = discovery_duration
        ledger.complete(result)
        print(f"COMPLETED {cycle}/3: {target['class_name']} ({result['pickup_outcome']})", flush=True)
    print("THREE OBJECT MISSION COMPLETE: " +
          ("FIXED WRIST, EMPTY gestures only, stopped at basket" if ledger.fixed_wrist_demo else
           "BASE-ONLY, no arm commands, stopped at basket" if ledger.base_only else
           "empty STOWED, stopped at basket"), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--confirm", default="")
    parser.add_argument("--base-only", action="store_true")
    parser.add_argument("--fixed-wrist-demo", action="store_true")
    parser.add_argument("--normal-arm", action="store_true")
    parser.add_argument("--confirm-fixed-arm", default="")
    parser.add_argument("--output", type=Path)
    parser.add_argument("--board-host", default="lzq@192.168.123.18")
    parser.add_argument("--board-manager", default="/home/lzq/Project/Go2_Codebase/integration/manage_go2_board_services.sh")
    parser.add_argument("--write-cycle-result", type=Path)
    parser.add_argument("--class-name", choices=sorted(MISSION_CLASSES))
    parser.add_argument("--pickup-outcome", choices=("held", "safe_empty_fallback"))
    parser.add_argument("--log-directory", type=Path)
    args = parser.parse_args()
    if sum((args.base_only, args.normal_arm, args.fixed_wrist_demo)) > 1:
        parser.error("demo, base-only and normal-arm modes are mutually exclusive")
    if args.write_cycle_result:
        if not args.class_name or not args.pickup_outcome or not args.log_directory:
            parser.error("cycle-result writing requires class, outcome and log directory")
        # Called only after the drop worker passes the live EMPTY/STOWED check.
        if args.fixed_wrist_demo:
            pickup_log = (args.log_directory / "gateway.log").read_text()
            drop_log = (args.log_directory / "drop_return_client.log").read_text()
            if ("FIXED WRIST PICK SIMULATED: EMPTY FOLDED VERIFIED" not in pickup_log
                    or "FIXED WRIST DEMO COMPLETE: gesture=front EMPTY FOLDED VERIFIED" not in drop_log):
                parser.error("fixed-wrist gesture verification checkpoints missing")
            atomic_json(args.write_cycle_result, {"class_name": args.class_name,
                "pickup_outcome": "simulated_fixed_wrist", "return_complete": True,
                "dock_complete": True, "drop_simulated": True, "pickup_gesture_verified": True,
                "drop_gesture_verified": True, "empty_fold_verified": True,
                "gripper_actions_sent": False, "arm_commands_sent": True,
                "log_directory": str(args.log_directory), "finished_at": datetime.now().isoformat()})
            return 0
        if args.base_only:
            if "BASE-ONLY DROP SIMULATED: dock verified; NO arm or gripper command sent." not in (
                    args.log_directory / "drop_return_client.log").read_text():
                parser.error("base-only visual docking checkpoint missing")
            atomic_json(args.write_cycle_result, {"class_name": args.class_name,
                "pickup_outcome": "skipped_fixed_arm", "return_complete": True,
                "dock_complete": True, "drop_simulated": True, "fixed_arm_secured": True,
                "arm_commands_sent": False, "log_directory": str(args.log_directory),
                "finished_at": datetime.now().isoformat()})
            return 0
        if "D1 DROP VERIFIED: READY_STOWED + PAYLOAD_EMPTY + POSE_STOWED" not in (
                args.log_directory / "drop_return_client.log").read_text():
            parser.error("drop worker has not verified live empty STOWED")
        atomic_json(args.write_cycle_result, {"class_name": args.class_name,
                    "pickup_outcome": args.pickup_outcome, "return_complete": True,
                    "dock_complete": True, "drop_complete": True, "empty_stowed_verified": True,
                    "log_directory": str(args.log_directory), "finished_at": datetime.now().isoformat()})
        return 0
    if not args.execute or args.confirm != "SUPERVISED_THREE_OBJECT_MISSION":
        parser.error("real mission requires --execute --confirm SUPERVISED_THREE_OBJECT_MISSION")
    if args.base_only and args.confirm_fixed_arm != "FIXED_EMPTY_ARM_SECURED":
        parser.error("base-only requires an empty mechanically secured arm confirmation")
    if args.fixed_wrist_demo and args.confirm_fixed_arm != "FIXED_WRIST_EMPTY_DEMO":
        parser.error("fixed-wrist demo requires the empty mechanically fixed wrist confirmation")
    directory = Path(__file__).resolve().parent
    output = (args.output or directory / "output" / "three_object_mission" /
              datetime.now().strftime("%Y%m%d_%H%M%S_%f")).resolve()
    output.mkdir(parents=True, exist_ok=False)
    ledger = MissionLedger(output / "mission_state.json", args.base_only, args.fixed_wrist_demo)
    supervisor = Supervisor(directory, output, args.board_host, args.board_manager)
    def interrupted(_signal, _frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, interrupted)
    try:
        run_mission(supervisor, ledger)
        return 0
    except (KeyboardInterrupt, Exception) as error:
        ledger.stopped(f"{type(error).__name__}: {error}")
        print(f"MISSION STOPPED: {error}; no automatic retry", file=sys.stderr)
        return 1
    finally:
        supervisor.cleanup()


if __name__ == "__main__":
    raise SystemExit(main())

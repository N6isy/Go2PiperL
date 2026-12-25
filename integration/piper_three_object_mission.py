#!/usr/bin/env python3
"""无线 Go2 + PiPER-L 三物巡检全流程总编排器（先见先锁 + 原地360°优先 + 正面精停正抓 + 返篮投放）。

完整闭环（每轮循环，直到所有目标类别完成）：
1. 起身站稳（第 2/3 轮在篮前投放完后先 50Hz 航向锁温和倒退 0.35m 离开篮沿）；
2. 先原地分步 360° 环视扫描（每步 45° + 锁腿切平衡 + 静止采帧），先看到剩余三类里的哪一个就锁定哪一个；
   若转满 360° 仍未看到，则自动拉起 Nav2 + frontier_explorer 在用户绘制的巡检区域内边走边看，
   连续 3 帧深度确认看到任一剩余物体后立即刹停退出 Nav2 并锁定该物体；
3. 正面 50Hz Look-Move-Lock 精靠近地面物体至清晰锚点（0.60..0.72m），再精准 50Hz 终段前推至
   2026-12-01 三次实机全通的黄金抓取中心（body_x=0.430m，狗头最前端 +9cm）；
4. Go2 安全趴下（StandDown）-> 调用 PiPER-L 正前方抓取（--side front）-> 严格 Fail-Closed
   拉取板端 result.json 核验 PICK_LIFT_CARRY_HELD；
5. Go2 自动起身 -> 调用实机已全通的 run_commissioning_return_only.sh（GO2_STANDING_PAYLOAD_HELD）
   完成 Nav2 返篮 -> 50Hz 篮前 ~0.19m 精停 -> 自动趴下 -> PiPER-L 前伸离狗头 30cm 开爪投放 -> 原路收回贴背；
6. 记账并进入下一轮，全部完成后保持篮前安全趴卧散热结束。
"""

from __future__ import annotations

import argparse
from datetime import datetime
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time
from typing import Any
from urllib.request import Request as UrlRequest, urlopen

import yaml

SCRIPT_DIR = Path(__file__).resolve().parent
REPO_ROOT = SCRIPT_DIR.parent
PIPER_DIR = REPO_ROOT / "manipulation" / "piper_l"
DEFAULT_GO2_SETUP = "/home/liuzeqi/EAI/go2/go2_ros2_nav/setup_go2_nav.sh"
DEFAULT_MISSION_YAML = SCRIPT_DIR / "config" / "real_mission.local.yaml"
DEFAULT_BOUNDARY_JSON = SCRIPT_DIR / "config" / "lab_full_v1_patrol_boundary.json"
DEFAULT_CYCLONE_XML = SCRIPT_DIR / "config" / "cyclonedds_wireless.xml"

from go2_look_move_object import atomic_write_json, read_detector_state, resolve_final_body_x_m  # noqa: E402
from pickup_watch_policy import MISSION_CLASSES  # noqa: E402
from piper_pick_handoff import (  # noqa: E402
    extract_run_directories,
    fetch_board_result,
    verify_pick_result,
)


def resolve_conda_exe() -> str:
    which_conda = shutil.which("conda")
    for candidate in (
        which_conda or "",
        os.environ.get("CONDA_EXE", ""),
        "/home/liuzeqi/miniconda3/condabin/conda",
        "/home/liuzeqi/miniconda3/bin/conda",
        "/home/liuzeqi/anaconda3/condabin/conda",
        "/home/liuzeqi/anaconda3/bin/conda",
    ):
        if candidate and Path(candidate).is_file():
            return candidate
    raise RuntimeError("未找到 conda 可执行文件，无法启动 isaaclab 前视三类物体检测流")


def resolve_patrol_boundary(mission_yaml: Path, explicit_boundary: Path | None) -> Path | None:
    if explicit_boundary is not None:
        return explicit_boundary.resolve() if explicit_boundary.is_file() else None
    try:
        doc = yaml.safe_load(mission_yaml.read_text(encoding="utf-8"))
        bfile = (doc.get("patrol") or {}).get("boundary_file")
        if bfile and Path(bfile).is_file():
            return Path(bfile).resolve()
    except Exception:
        pass
    if DEFAULT_BOUNDARY_JSON.is_file():
        return DEFAULT_BOUNDARY_JSON.resolve()
    return None


def parse_class_list(csv_text: str) -> list[str]:
    classes = [c.strip() for c in csv_text.split(",") if c.strip()]
    if not classes:
        raise ValueError("目标类别列表不能为空")
    invalid = [c for c in classes if c not in MISSION_CLASSES]
    if invalid:
        raise ValueError(f"不支持的目标类别: {invalid}（仅支持 {sorted(MISSION_CLASSES)}）")
    # 去重保序
    seen: set[str] = set()
    ordered: list[str] = []
    for c in classes:
        if c not in seen:
            seen.add(c)
            ordered.append(c)
    return ordered


def _ros_clean_env() -> dict[str, str]:
    env = dict(os.environ)
    for k in ("CONDA_PREFIX", "CONDA_DEFAULT_ENV", "CONDA_PROMPT_MODIFIER", "VIRTUAL_ENV"):
        env.pop(k, None)
    env["UNITREE_NET_IFACE"] = "wlp4s0"
    env["ROS_DOMAIN_ID"] = "0"
    if DEFAULT_CYCLONE_XML.is_file():
        env.setdefault("CYCLONEDDS_URI", f"file://{DEFAULT_CYCLONE_XML}")
    env.setdefault("GO2_RGBD_HOST", "192.168.123.117")
    env.setdefault("GO2_TASK_RGBD_RELAY", "127.0.0.1:5606")
    env.setdefault("GO2_TASK_DASHBOARD", "1")
    return env


def run_ros_bash(
    go2_setup: str,
    cmd_body: str,
    *,
    check: bool = True,
    timeout: float | None = None,
    capture_output: bool = False,
) -> subprocess.CompletedProcess:
    script = (
        "set -eo pipefail\n"
        "export UNITREE_NET_IFACE=wlp4s0\n"
        "export ROS_DOMAIN_ID=0\n"
        "set +u\n"
        f'source "{go2_setup}"\n'
        "set -u\n"
        f"{cmd_body}\n"
    )
    return subprocess.run(
        ["/bin/bash", "--noprofile", "--norc", "-c", script],
        env=_ros_clean_env(),
        check=check,
        timeout=timeout,
        capture_output=capture_output,
        text=capture_output,
    )


def stop_process_group(proc: subprocess.Popen | None, *, wait_s: float = 12.0) -> None:
    if proc is None or proc.poll() is not None:
        return
    try:
        os.killpg(proc.pid, signal.SIGINT)
    except ProcessLookupError:
        return
    try:
        proc.wait(timeout=wait_s)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(proc.pid, signal.SIGTERM)
        except ProcessLookupError:
            return
        try:
            proc.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass


class PiperThreeObjectMission:
    def __init__(self, args: argparse.Namespace) -> None:
        self.args = args
        self.classes = parse_class_list(args.classes)
        self.run_root = (
            args.output
            if args.output is not None
            else SCRIPT_DIR / "output" / "piper_three_object_mission" / datetime.now().strftime("%Y%m%d_%H%M%S")
        )
        self.run_root.mkdir(parents=True, exist_ok=True)
        self.ledger_path = self.run_root / "mission_ledger.json"
        self.detector_state_file = self.run_root / "front_detector_state.json"
        self.detector_ready_file = self.run_root / "front_detector_ready.json"
        self.detector_log_path = self.run_root / "front_detector.log"
        self.detector_proc: subprocess.Popen | None = None
        self.patrol_nav_proc: subprocess.Popen | None = None
        self.avoidance_lease = False
        self.boundary_file = resolve_patrol_boundary(args.mission_yaml, args.boundary_file)
        self.patrol_mode = str(getattr(args, "patrol_mode", "waypoint"))
        self.grasp_backend = str(getattr(args, "grasp_backend", "legacy"))
        self.last_found_map_xy: tuple[float, float] | None = None
        self.ledger: dict[str, Any] = {
            "schema_version": 1,
            "mode": "wireless_piper_front_three_object_mission",
            "status": "starting",
            "remaining": list(self.classes),
            "completed": [],
            "cycles": [],
            "boundary_file": str(self.boundary_file) if self.boundary_file else None,
            "final_body_x_m": float(args.final_body_x),
            "started_at": datetime.now().isoformat(),
        }
        self._save_ledger()

    def _save_ledger(self) -> None:
        atomic_write_json(self.ledger_path, self.ledger)
        # 同步写一份到工作台默认监听目录，让 http://127.0.0.1:8765 实时显示三物进度与当前目标
        try:
            dash_ledger = SCRIPT_DIR / "output" / "three_object_mission" / self.run_root.name / "mission_state.json"
            atomic_write_json(dash_ledger, self.ledger)
        except Exception:
            pass

    def _publish_dashboard_stage(self, stage: str) -> None:
        try:
            payload = {
                "kind": "task_stage",
                "stage": stage,
                "mission_started_at": self.ledger.get("started_at"),
                "cycle_started_at": self.ledger.get("cycle_started_at", self.ledger.get("started_at")),
            }
            req = UrlRequest(
                "http://127.0.0.1:8765/api/perception",
                data=json.dumps(payload).encode("utf-8"),
                headers={"Content-Type": "application/json"},
            )
            with urlopen(req, timeout=0.3):
                pass
        except Exception:
            pass

    def _manage_avoidance(self, operation: str, confirm: str) -> None:
        run_ros_bash(
            self.args.go2_setup,
            f'/usr/bin/python3 "{SCRIPT_DIR / "manage_return_obstacle_avoidance.py"}" "{operation}" --confirm "{confirm}"',
            check=True,
            timeout=30.0,
        )

    def _acquire_avoidance_off(self) -> None:
        if not self.avoidance_lease:
            self.avoidance_lease = True
            self._manage_avoidance("prepare-disable", "ATTENDED_RETURN_AVOIDANCE_OFF")

    def _release_avoidance_off(self) -> None:
        if self.avoidance_lease:
            self._manage_avoidance("stop-and-restore", "RESTORE_AVOIDANCE_AND_STOP")
            self.avoidance_lease = False

    def _check_thermal_and_localization(self, *, check_loc: bool = True) -> None:
        run_ros_bash(
            self.args.go2_setup,
            f'/usr/bin/python3 "{SCRIPT_DIR / "piper_return_guard.py"}" --check-thermal --timeout 6.0',
            check=True,
            timeout=20.0,
        )
        if check_loc:
            run_ros_bash(
                self.args.go2_setup,
                f'/usr/bin/python3 "{SCRIPT_DIR / "check_return_localization.py"}"',
                check=True,
                timeout=25.0,
            )

    def _start_front_detector(self) -> None:
        conda_exe = resolve_conda_exe()
        env = dict(os.environ)
        env["PYTHONUNBUFFERED"] = "1"
        env["GO2_RGBD_HOST"] = self.args.rgbd_host
        env["GO2_TASK_RGBD_RELAY"] = "127.0.0.1:5606"
        env["GO2_TASK_DASHBOARD"] = "1"
        log_f = self.detector_log_path.open("w", encoding="utf-8")
        cmd = [
            conda_exe,
            "run",
            "--no-capture-output",
            "-n",
            self.args.conda_env,
            "python",
            str(SCRIPT_DIR / "front_object_detector_stream.py"),
            "--rgbd-host",
            self.args.rgbd_host,
            "--state-file",
            str(self.detector_state_file),
            "--ready-file",
            str(self.detector_ready_file),
        ]
        self.detector_proc = subprocess.Popen(
            cmd,
            stdout=log_f,
            stderr=subprocess.STDOUT,
            env=env,
            start_new_session=True,
        )
        deadline = time.monotonic() + 45.0
        while time.monotonic() < deadline:
            if self.detector_proc.poll() is not None:
                raise RuntimeError(f"前视三类检测流提前退出，请查看 {self.detector_log_path}")
            if self.detector_ready_file.is_file():
                print("[MISSION] 前视三类物体检测流已预热就绪（热服务全程复用）。", flush=True)
                return
            time.sleep(0.3)
        raise RuntimeError(f"等待前视三类检测流首帧超时，请查看 {self.detector_log_path}")

    def _preflight(self) -> None:
        print("=" * 68, flush=True)
        print("Go2 + PiPER-L 无线三物巡检全流程任务启动", flush=True)
        print(f"  目标队列: {self.classes}", flush=True)
        print(f"  巡检区域: {self.boundary_file or '未指定(全图自由区)'}", flush=True)
        print(f"  正面黄金停靠: body_x={self.args.final_body_x:.3f}m (狗头前端 +9cm)", flush=True)
        print(f"  日志目录: {self.run_root}", flush=True)
        print("=" * 68, flush=True)

        print("[预检 1/4] 核验 Go2 电机温度(<65°C) 与 lab_full_v1 纯定位状态...", flush=True)
        self._check_thermal_and_localization(check_loc=not bool((self.args.resume_pick or "").strip()))

        print("[预检 2/4] 启动/复用板端双相机与监看台 (http://127.0.0.1:8765)...", flush=True)
        subprocess.run(
            ["bash", str(PIPER_DIR / "run_go2.sh"), "start", "--transport", "wireless"],
            check=True,
            timeout=45.0,
        )
        subprocess.run(
            [
                "bash",
                str(SCRIPT_DIR / "run_task_dashboard.sh"),
                "--open-once",
                "--wireless",
                "--host",
                self.args.rgbd_host,
                "--board",
                self.args.board_host,
                "--wrist-mjpeg-url",
                "http://127.0.0.1:18866/stream.mjpg",
            ],
            check=True,
            timeout=30.0,
        )
        env_relay = dict(os.environ)
        env_relay["GO2_TASK_RGBD_RELAY"] = "127.0.0.1:5606"
        subprocess.run(
            ["/usr/bin/python3", str(SCRIPT_DIR / "wait_front_rgbd_ready.py"), "--timeout", "15"],
            env=env_relay,
            check=True,
            timeout=25.0,
        )

        print("[预检 3/4] 核验 PiPER-L 贴背平衡准备位...", flush=True)
        subprocess.run(
            ["/usr/bin/python3", str(SCRIPT_DIR / "piper_return_guard.py"), "--check-piper-carry"],
            check=True,
            timeout=15.0,
        )

        print("[预检 4/4] 启动常驻前视三类物体检测流（conda isaaclab）...", flush=True)
        self._start_front_detector()

    def _run_patrol_until_target(
        self, cycle_idx: int, remaining: list[str]
    ) -> tuple[str, tuple[float, float] | None, tuple[float, float] | None]:
        """扫描未命中时，在巡检区内启动 Nav2 边走边看（默认 3 视点确定性巡检，支持 --patrol-mode frontier 回退）。"""
        patrol_log = (self.run_root / f"cycle_{cycle_idx}_patrol_nav.log").open("w", encoding="utf-8")
        boundary_arg = f'boundary_file:="{self.boundary_file}"' if self.boundary_file else 'boundary_file:=""'
        launch_cmd = (
            "set -eo pipefail\n"
            "export UNITREE_NET_IFACE=wlp4s0 ROS_DOMAIN_ID=0\n"
            "set +u\n"
            f'source "{self.args.go2_setup}"\n'
            "set -u\n"
            f'exec ros2 launch "{SCRIPT_DIR / "return_to_drop_navigation.launch.py"}" '
            f'use_existing_localization:=true speed:=0.14 angular_speed:=0.22 use_rviz:=false {boundary_arg}\n'
        )
        self.patrol_nav_proc = subprocess.Popen(
            ["/bin/bash", "--noprofile", "--norc", "-c", launch_cmd],
            stdout=patrol_log,
            stderr=subprocess.STDOUT,
            env=_ros_clean_env(),
            start_new_session=True,
        )
        try:
            if self.patrol_mode == "waypoint":
                patrol_res_file = self.run_root / f"cycle_{cycle_idx}_waypoint_patrol.json"
                last_xy_flag = (
                    f'--last-found-xy "{self.last_found_map_xy[0]:.3f},{self.last_found_map_xy[1]:.3f}" '
                    if self.last_found_map_xy is not None
                    else ""
                )
                boundary_flag = f'--boundary-file "{self.boundary_file}" ' if self.boundary_file else ""
                print(
                    f"[CYCLE {cycle_idx}] 扫描未见剩余物体，启动确定性 3 视点巡检寻找 {remaining}"
                    f"（last_found_xy={self.last_found_map_xy}，自动屏蔽黄篮 0.80m 禁区）...",
                    flush=True,
                )
                wp_res = run_ros_bash(
                    self.args.go2_setup,
                    f'/usr/bin/python3 "{SCRIPT_DIR / "patrol_waypoint_runner.py"}" '
                    f'--classes "{",".join(remaining)}" '
                    f'--mission-yaml "{self.args.mission_yaml}" '
                    f'{boundary_flag}'
                    f'--detector-state-file "{self.detector_state_file}" '
                    f'--result-file "{patrol_res_file}" '
                    f'{last_xy_flag}'
                    f'--timeout-s {float(self.args.patrol_timeout):.1f} '
                    f'--execute --confirm GO2_WAYPOINT_PATROL',
                    check=False,
                    timeout=float(self.args.patrol_timeout) + 60.0,
                )
                stop_process_group(self.patrol_nav_proc)
                self.patrol_nav_proc = None
                self._manage_avoidance("handoff", "STOP_BEFORE_VISUAL_HANDOFF")

                if wp_res.returncode == 0 and patrol_res_file.is_file():
                    wp_data = json.loads(patrol_res_file.read_text(encoding="utf-8"))
                    locked_cls = str(wp_data["class_name"])
                    raw_xy = wp_data.get("map_xy")
                    found_xy = (float(raw_xy[0]), float(raw_xy[1])) if isinstance(raw_xy, list) and len(raw_xy) == 2 else None
                    found_body_xy: tuple[float, float] | None = None
                    if "body_x" in wp_data and "body_y" in wp_data:
                        found_body_xy = (float(wp_data["body_x"]), float(wp_data["body_y"]))
                    return locked_cls, found_xy, found_body_xy
                raise RuntimeError(f"确定性 3 视点巡检未发现剩余目标 {remaining} (code={wp_res.returncode})")

            # 旧 frontier_explorer 回退模式（--patrol-mode frontier）
            print(f"[CYCLE {cycle_idx}] 360°未见剩余物体，等待巡检导航栈与 global_costmap 就绪后在巡检区内寻找 {remaining}...", flush=True)
            started_ok = False
            service_deadline = time.monotonic() + 50.0
            while time.monotonic() < service_deadline:
                if self.patrol_nav_proc.poll() is not None:
                    raise RuntimeError("巡检导航栈提前退出")
                res = run_ros_bash(
                    self.args.go2_setup,
                    'timeout 8 ros2 service call /exploration/start std_srvs/srv/Trigger "{}"',
                    check=False,
                    timeout=12.0,
                    capture_output=True,
                )
                out_txt = (res.stdout or "") + "\n" + (res.stderr or "")
                if res.returncode == 0 and ("success=True" in out_txt or "success: true" in out_txt.lower()):
                    started_ok = True
                    break
                time.sleep(1.5)
            if not started_ok:
                raise RuntimeError("等待 /exploration/start 返回 success=True 超时（global_costmap 未就绪）")

            print(f"[CYCLE {cycle_idx}] 框内巡检已启动，边走边看剩余类别: {remaining}", flush=True)
            allowed = set(remaining)
            streak: dict[str, int] = {}
            last_seq = 0
            watch_deadline = time.monotonic() + float(self.args.patrol_timeout)
            locked_cls = None
            locked_body_xy: tuple[float, float] | None = None
            while time.monotonic() < watch_deadline:
                if self.patrol_nav_proc.poll() is not None:
                    raise RuntimeError("巡检导航栈中途退出")
                st = read_detector_state(self.detector_state_file, max_age_s=2.5)
                if st is None:
                    streak.clear()
                    time.sleep(0.08)
                    continue
                seq = int(st.get("seq", 0))
                if seq <= last_seq:
                    time.sleep(0.05)
                    continue
                last_seq = seq
                present_targets: dict[str, dict[str, Any]] = {}
                for t in st.get("targets", []):
                    cname = t.get("class_name")
                    if cname in allowed and cname not in present_targets:
                        present_targets[str(cname)] = t
                for c in list(streak.keys()):
                    if c not in present_targets:
                        streak.pop(c, None)
                for c, tinfo in present_targets.items():
                    streak[c] = streak.get(c, 0) + 1
                    if streak[c] >= 3:
                        locked_cls = c
                        if "body_x" in tinfo and "body_y" in tinfo:
                            locked_body_xy = (float(tinfo["body_x"]), float(tinfo["body_y"]))
                        break
                if locked_cls is not None:
                    print(f"[CYCLE {cycle_idx}] 巡检途中连续 3 帧锁定目标: {locked_cls}！立即停止巡检。", flush=True)
                    break
                time.sleep(0.05)

            # 先停探索服务再停 Nav2 进程组
            run_ros_bash(
                self.args.go2_setup,
                'timeout 8 ros2 service call /exploration/stop std_srvs/srv/Trigger "{}" || true',
                check=False,
                timeout=12.0,
            )
            stop_process_group(self.patrol_nav_proc)
            self.patrol_nav_proc = None
            self._manage_avoidance("handoff", "STOP_BEFORE_VISUAL_HANDOFF")

            if locked_cls is None:
                raise RuntimeError(f"巡检超时（{self.args.patrol_timeout:.0f}s）未发现剩余目标 {remaining}")
            return locked_cls, None, locked_body_xy
        finally:
            if self.patrol_nav_proc is not None:
                stop_process_group(self.patrol_nav_proc)
                self.patrol_nav_proc = None
            patrol_log.close()

    def _execute_front_pick(self, cycle_idx: int, target_cls: str) -> dict[str, Any]:
        # 仅对无物理碰撞、无硬件故障的偶发软失败自动收回贴背位重试；碰撞/过流/CAN故障仍严格停机
        recoverable_patterns = (
            "camera frame timestamp is stale",
            "SDK waypoint endpoint not stable",
            "planned hover orientation/FK mismatch",
            "one depth-verified",
            "refined ground normal",
            "低于D1粗定位门槛",
            "silhouette inconsistent",
            "碗口圆拟合尺寸或轮廓支持率与已知实物不符",
            "bowl circle/model dimension mismatch",
            "闭爪真实反馈宽度异常",
            "抬升后夹爪宽度骤降",
            "近距细校验",
            "6-DoF 观察帧未检出目标",
        )
        print(
            f"[CYCLE {cycle_idx}] Step 3: Go2 安全趴下 -> PiPER-L 正前方抓取 {target_cls} "
            f"(backend={self.grasp_backend})...",
            flush=True,
        )
        self._publish_dashboard_stage("pickup")
        subprocess.run(
            ["bash", str(SCRIPT_DIR / "go2_posture.sh"), "lie", "--wireless"],
            check=True,
            timeout=30.0,
        )
        pick_cmd = [
            "bash",
            str(PIPER_DIR / "run_go2.sh"),
            "start",
            "--transport",
            "wireless",
            "--fast-prepare",
            "--grasp-backend",
            self.grasp_backend,
            "--object",
            target_cls,
            "--side",
            "front",
            "--sdk-checked-waypoints",
            "--execute",
            "--confirm",
            "ATTENDED_GO2_PIPER",
        ]
        max_attempts = 3
        last_err = ""
        for attempt in range(1, max_attempts + 1):
            pick_log_path = self.run_root / f"cycle_{cycle_idx}_pick_{target_cls}_try{attempt}.log"
            captured_lines: list[str] = []
            with pick_log_path.open("w", encoding="utf-8") as log_f:
                proc = subprocess.Popen(
                    pick_cmd,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT,
                    text=True,
                    bufsize=1,
                )
                assert proc.stdout is not None
                for line in proc.stdout:
                    captured_lines.append(line)
                    log_f.write(line)
                    log_f.flush()
                    print(line, end="", flush=True)
                returncode = proc.wait(timeout=420.0)
            combined = "".join(captured_lines)
            if returncode == 0:
                local_dir, board_dir = extract_run_directories(combined)
                board_res = fetch_board_result(board_dir, transport="wireless", timeout=20)
                verify_pick_result(board_res, expected_object=target_cls, expected_side="front")
                print(
                    f"[CYCLE {cycle_idx}] PICK VERIFIED: PICK_LIFT_CARRY_HELD object={target_cls} side=front board_dir={board_dir}",
                    flush=True,
                )
                return {"local_dir": local_dir, "board_dir": board_dir, "board_result": board_res}

            last_err = f"PiPER-L 正前方抓取 {target_cls} 失败 (attempt={attempt}/{max_attempts}, code={returncode})，日志: {pick_log_path}"
            is_recoverable = any(pat in combined for pat in recoverable_patterns)
            if attempt < max_attempts and is_recoverable:
                print(
                    f"[CYCLE {cycle_idx}] 检测到无碰撞偶发软失败 (attempt={attempt}/{max_attempts})，"
                    "自动收回贴背位并原地重抓（不重走前序流程）...",
                    flush=True,
                )
                subprocess.run(
                    [
                        "bash",
                        str(PIPER_DIR / "run_go2.sh"),
                        "recover",
                        "--transport",
                        "wireless",
                        "--execute",
                        "--confirm",
                        "ATTENDED_GO2_PIPER",
                    ],
                    check=True,
                    timeout=90.0,
                )
                continue
            raise RuntimeError(last_err)
        raise RuntimeError(last_err)

    def run(self) -> int:
        try:
            self._preflight()
            total = len(self.classes)
            while self.ledger["remaining"]:
                cycle_idx = len(self.ledger["completed"]) + 1
                cycle_t0 = time.monotonic()
                remaining = list(self.ledger["remaining"])
                self.ledger["cycle_started_at"] = datetime.now().isoformat()
                self.ledger["status"] = "discover"
                self._save_ledger()
                self._publish_dashboard_stage("pickup")
                print("\n" + "=" * 68, flush=True)
                print(f"[CYCLE {cycle_idx}/{total}] 开始新一轮巡检，剩余目标: {remaining}", flush=True)
                print("=" * 68, flush=True)

                # 第 1 轮预检已查过定位和温度；后续轮次只做快速温度安全门禁
                if cycle_idx > 1:
                    run_ros_bash(
                        self.args.go2_setup,
                        f'/usr/bin/python3 "{SCRIPT_DIR / "piper_return_guard.py"}" --check-thermal --timeout 6.0',
                        check=True,
                        timeout=20.0,
                    )

                resume_target = (self.args.resume_pick or "").strip() if cycle_idx == 1 else ""
                if resume_target:
                    if resume_target not in remaining:
                        raise ValueError(f"--resume-pick={resume_target} 不在剩余队列 {remaining} 中")
                    target_cls = resume_target
                    discovery_source = "resume_pick"
                    print(f"[CYCLE {cycle_idx}] 断点续跑模式：跳过寻物与靠近，原地直接抓取 {target_cls}！", flush=True)
                else:
                    # 确保站稳在 BalanceStand (mode=1)
                    subprocess.run(
                        ["bash", str(SCRIPT_DIR / "go2_posture.sh"), "stand", "--wireless"],
                        check=True,
                        timeout=35.0,
                    )

                    # 获取临时避障租约，用于退离篮沿 / 360°扫描 / 框内巡检 / 正面精停
                    self._acquire_avoidance_off()

                    # 第 2/3 轮刚在篮前放完物，先温和倒退离开篮沿防刮碰
                    if cycle_idx > 1 and float(self.args.backoff_after_drop_m) > 0.01:
                        print(f"[CYCLE {cycle_idx}] 投放后先 50Hz 航向锁温和倒退 {self.args.backoff_after_drop_m:.2f}m 离开篮沿...", flush=True)
                        run_ros_bash(
                            self.args.go2_setup,
                            f'/usr/bin/python3 "{SCRIPT_DIR / "go2_look_move_object.py"}" '
                            f'--mode back-off --distance-m {float(self.args.backoff_after_drop_m):.3f} '
                            f'--execute --confirm GO2_OBJECT_LOOK_MOVE',
                            check=True,
                            timeout=30.0,
                        )

                    # Step 1A: 原地扫描找下一件（第 2/3 轮在 waypoint 模式下启用 --infield-sector-scan 跳过背对场地盲区，
                    # 且全程透传 --mission-yaml 严格屏蔽黄篮 0.80m 禁区与场外伪检）
                    scan_result_file = self.run_root / f"cycle_{cycle_idx}_scan360.json"
                    scan_max_steps = int(self.args.first_cycle_scan_steps) if cycle_idx == 1 else 0
                    use_infield_sector = (cycle_idx > 1 and self.patrol_mode == "waypoint")
                    infield_flag = "--infield-sector-scan " if use_infield_sector else ""
                    boundary_flag = f'--boundary-file "{self.boundary_file}" ' if self.boundary_file else ""
                    found_map_xy: tuple[float, float] | None = None
                    found_body_xy: tuple[float, float] | None = None
                    scan_res = run_ros_bash(
                        self.args.go2_setup,
                        f'/usr/bin/python3 "{SCRIPT_DIR / "go2_look_move_object.py"}" '
                        f'--mode scan360 --classes "{",".join(remaining)}" '
                        f'--detector-state-file "{self.detector_state_file}" '
                        f'--result-file "{scan_result_file}" '
                        f'--mission-yaml "{self.args.mission_yaml}" '
                        f'{boundary_flag}'
                        f'--scan-step-deg {float(self.args.scan_step_deg):.1f} '
                        f'--scan-max-steps {scan_max_steps} '
                        f'--scan-dwell-s {float(self.args.scan_dwell_s):.2f} '
                        f'{infield_flag}'
                        f'--execute --confirm GO2_OBJECT_LOOK_MOVE',
                        check=False,
                        timeout=90.0,
                    )
                    if scan_res.returncode == 0 and scan_result_file.is_file():
                        scan_data = json.loads(scan_result_file.read_text(encoding="utf-8"))
                        target_cls = str(scan_data["class_name"])
                        discovery_source = str(scan_data.get("source", "scan360"))
                        raw_xy = scan_data.get("target_map_xy")
                        if isinstance(raw_xy, list) and len(raw_xy) == 2:
                            found_map_xy = (float(raw_xy[0]), float(raw_xy[1]))
                        if "body_x_m" in scan_data and "body_y_m" in scan_data:
                            found_body_xy = (float(scan_data["body_x_m"]), float(scan_data["body_y_m"]))
                    elif scan_res.returncode == 10:
                        # Step 1B: 原地未看到 -> 切入框内 Nav2 巡检（默认 3 视点确定性巡检，最多重试 2 次）
                        patrol_ok = False
                        for p_try in range(1, 3):
                            try:
                                target_cls, found_map_xy, found_body_xy = self._run_patrol_until_target(cycle_idx, remaining)
                                discovery_source = "waypoint_patrol" if self.patrol_mode == "waypoint" else "patrol_nav"
                                patrol_ok = True
                                break
                            except Exception as p_err:
                                if p_try >= 2:
                                    raise
                                print(
                                    f"[CYCLE {cycle_idx}] 框内巡检第 {p_try} 次未命中 ({p_err})，重试 1 次...",
                                    flush=True,
                                )
                        assert patrol_ok
                    else:
                        raise RuntimeError(f"原地扫描异常退出 (code={scan_res.returncode})")

                    if found_map_xy is not None:
                        self.last_found_map_xy = found_map_xy

                    self.ledger["current_class"] = target_cls
                    self.ledger["status"] = f"cycle_{cycle_idx}_approach_{target_cls}"
                    self._save_ledger()

                    # Step 2: 正面 50Hz Look-Move-Lock 精停到实测黄金位（偶发未收敛自动微退 15cm 重试 1 次）
                    approach_result_file = self.run_root / f"cycle_{cycle_idx}_approach_{target_cls}.json"
                    target_final_x = resolve_final_body_x_m(target_cls, float(self.args.final_body_x))
                    print(f"[CYCLE {cycle_idx}] Step 2: 正面 50Hz 精靠近 {target_cls} 至 body_x={target_final_x:.3f}m...", flush=True)
                    for a_try in range(1, 3):
                        hint_flags = ""
                        if a_try == 1 and found_body_xy is not None:
                            hint_flags = f"--hint-body-x {found_body_xy[0]:.3f} --hint-body-y {found_body_xy[1]:.3f} "
                        app_res = run_ros_bash(
                            self.args.go2_setup,
                            f'/usr/bin/python3 "{SCRIPT_DIR / "go2_look_move_object.py"}" '
                            f'--mode approach --target-class "{target_cls}" '
                            f'--detector-state-file "{self.detector_state_file}" '
                            f'--result-file "{approach_result_file}" '
                            f'--mission-yaml "{self.args.mission_yaml}" '
                            f'{boundary_flag}'
                            f'{hint_flags}'
                            f'--final-body-x {target_final_x:.3f} '
                            f'--execute --confirm GO2_OBJECT_LOOK_MOVE',
                            check=False,
                            timeout=95.0,
                        )
                        if app_res.returncode == 0:
                            break
                        if a_try < 2:
                            print(
                                f"[CYCLE {cycle_idx}] 正面精停第 {a_try} 次未收敛 (code={app_res.returncode})，"
                                "自动温和微退 0.15m 后重试 1 次...",
                                flush=True,
                            )
                            run_ros_bash(
                                self.args.go2_setup,
                                f'/usr/bin/python3 "{SCRIPT_DIR / "go2_look_move_object.py"}" '
                                f'--mode back-off --distance-m 0.150 '
                                f'--execute --confirm GO2_OBJECT_LOOK_MOVE',
                                check=False,
                                timeout=25.0,
                            )
                            continue
                        raise RuntimeError(f"正面精靠近 {target_cls} 失败 (code={app_res.returncode})")

                    # 正面精停完成后释放独立避障租约，准备趴下抓取
                    self._release_avoidance_off()

                self.ledger["current_class"] = target_cls

                # Step 3: 趴下 + PiPER-L 正前方抓取 + 严格核验 PICK_LIFT_CARRY_HELD
                self.ledger["status"] = f"cycle_{cycle_idx}_pick_{target_cls}"
                self._save_ledger()
                pick_info = self._execute_front_pick(cycle_idx, target_cls)

                # Step 4: 自动起身 + 携物返篮 + 篮前 ~0.19m 精停 + 趴下前伸 30cm 开爪投放
                self.ledger["status"] = f"cycle_{cycle_idx}_return_and_drop_{target_cls}"
                self._save_ledger()
                self._publish_dashboard_stage("return")
                print(f"[CYCLE {cycle_idx}] Step 4: 起身 -> 携物返篮 -> 篮前精停 ~0.19m -> 趴下前伸 30cm 开爪投放...", flush=True)
                subprocess.run(
                    ["bash", str(SCRIPT_DIR / "go2_posture.sh"), "stand", "--wireless"],
                    check=True,
                    timeout=35.0,
                )
                return_cmd = [
                    "bash",
                    str(SCRIPT_DIR / "run_commissioning_return_only.sh"),
                    "--execute",
                    "--confirm",
                    "GO2_STANDING_PAYLOAD_HELD",
                    "--use-existing-localization",
                ]
                return_env = dict(os.environ)
                return_env["GO2_FAST_HANDOFF"] = "1"
                return_ok = False
                last_ret_code = 0
                for r_try in range(1, 4):
                    ret_proc = subprocess.run(return_cmd, env=return_env, check=False, timeout=240.0)
                    last_ret_code = ret_proc.returncode
                    if last_ret_code == 0:
                        return_ok = True
                        break
                    if r_try >= 3:
                        break
                    # 重试前核验机械臂仍稳稳携物，避免异常状态下盲目重试
                    subprocess.run(
                        ["/usr/bin/python3", str(SCRIPT_DIR / "piper_return_guard.py"), "--check-piper-carry", "--require-payload"],
                        check=True,
                        timeout=15.0,
                    )
                    if last_ret_code == 3:
                        print(
                            f"[CYCLE {cycle_idx}] 返篮起步预检被拦 (try={r_try}/3, code=3)，"
                            "自动 50Hz 温和直退 0.25m 后重试返篮...",
                            flush=True,
                        )
                        self._acquire_avoidance_off()
                        run_ros_bash(
                            self.args.go2_setup,
                            f'/usr/bin/python3 "{SCRIPT_DIR / "go2_look_move_object.py"}" '
                            f'--mode back-off --distance-m 0.250 '
                            f'--execute --confirm GO2_OBJECT_LOOK_MOVE',
                            check=False,
                            timeout=30.0,
                        )
                        self._release_avoidance_off()
                    elif last_ret_code in (5, 7):
                        print(
                            f"[CYCLE {cycle_idx}] 返篮视觉停靠偶发未收敛 (try={r_try}/3, code={last_ret_code})，"
                            "自动重新接管返篮精停...",
                            flush=True,
                        )
                    else:
                        break
                if not return_ok:
                    raise RuntimeError(f"携物返篮与投放失败 (code={last_ret_code})")

                # Step 5: 记账本轮完成（此时 Go2 已安全趴在篮前，PiPER-L 已收回贴背位）
                self.ledger["remaining"].remove(target_cls)
                self.ledger["completed"].append(target_cls)
                self.ledger["current_class"] = None
                self.ledger["cycles"].append(
                    {
                        "cycle": cycle_idx,
                        "class_name": target_cls,
                        "discovery_source": discovery_source,
                        "patrol_mode": self.patrol_mode,
                        "grasp_backend": self.grasp_backend,
                        "target_map_xy": list(self.last_found_map_xy) if self.last_found_map_xy is not None else None,
                        "board_pick_dir": pick_info["board_dir"],
                        "duration_s": round(time.monotonic() - cycle_t0, 1),
                        "finished_at": datetime.now().isoformat(),
                    }
                )
                self._save_ledger()
                print(
                    f"[CYCLE {cycle_idx}/{total}] COMPLETED: {target_cls} 抓取+返篮+投放全闭环完成！剩余: {self.ledger['remaining']}",
                    flush=True,
                )

            self.ledger["status"] = "complete"
            self.ledger["finished_at"] = datetime.now().isoformat()
            self._save_ledger()
            print("\n" + "=" * 68, flush=True)
            print(f"THREE OBJECT MISSION COMPLETE: 全部完成 {self.ledger['completed']}！Go2 已安全趴在篮前散热。", flush=True)
            print(f"账本日志: {self.ledger_path}", flush=True)
            print("=" * 68, flush=True)
            return 0
        except Exception as err:
            self.ledger["status"] = "stopped"
            self.ledger["error"] = str(err)
            self.ledger["finished_at"] = datetime.now().isoformat()
            self._save_ledger()
            print(f"MISSION STOPPED (Fail-Closed): {err}", file=sys.stderr, flush=True)
            return 1
        finally:
            if self.patrol_nav_proc is not None:
                stop_process_group(self.patrol_nav_proc)
                self.patrol_nav_proc = None
            try:
                self._release_avoidance_off()
            except Exception as err:
                print(f"WARNING: 恢复独立避障失败: {err}", file=sys.stderr, flush=True)
            if self.detector_proc is not None:
                stop_process_group(self.detector_proc)
                self.detector_proc = None


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--confirm", default="")
    parser.add_argument("--classes", default="yellow_cube,zucchini,bowl", help="任务目标列表（逗号分隔）")
    parser.add_argument("--resume-pick", default="", help="断点续跑：首轮跳过寻物靠近，原地直接抓取指定物体")
    parser.add_argument("--mission-yaml", type=Path, default=DEFAULT_MISSION_YAML)
    parser.add_argument("--boundary-file", type=Path, default=None, help="巡检区域多边形 JSON（默认自动读取 real_mission.local.yaml）")
    parser.add_argument("--go2-setup", default=DEFAULT_GO2_SETUP)
    parser.add_argument("--conda-env", default=os.environ.get("GO2_VISION_CONDA_ENV", "isaaclab"))
    parser.add_argument("--rgbd-host", default=os.environ.get("GO2_RGBD_HOST", "192.168.123.117"))
    parser.add_argument("--board-host", default=os.environ.get("GO2_BOARD_HOST", "lzq@192.168.123.117"))
    parser.add_argument("--final-body-x", type=float, default=0.300, help="正前方抓取停靠中心站立 body_x (m)")
    parser.add_argument("--backoff-after-drop-m", type=float, default=0.35, help="投放完后倒退离开篮沿距离 (m)")
    parser.add_argument("--scan-step-deg", type=float, default=45.0)
    parser.add_argument("--first-cycle-scan-steps", type=int, default=0, help="第1轮扫描步数（0=完整360°，1=仅看眼前直接进巡检区）")
    parser.add_argument("--scan-dwell-s", type=float, default=1.4)
    parser.add_argument("--patrol-mode", choices=("waypoint", "frontier"), default="waypoint", help="巡检模式（默认确定性3视点 waypoint；传 frontier 一键回退旧探索器）")
    parser.add_argument("--grasp-backend", choices=("legacy", "grasp6dof"), default="legacy", help="机械臂抓取后端（默认保持 legacy 17步；传 grasp6dof 启用纯板端6-DoF点云抓取）")
    parser.add_argument("--patrol-timeout", type=float, default=180.0)
    parser.add_argument("--output", type=Path, default=None)
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    classes = parse_class_list(args.classes)
    boundary = resolve_patrol_boundary(args.mission_yaml, args.boundary_file)
    if not args.execute:
        print(
            f"PIPER THREE-OBJECT MISSION DRY-RUN: classes={classes} "
            f"patrol_mode={args.patrol_mode} grasp_backend={args.grasp_backend} "
            f"boundary={boundary or 'unbounded'} final_body_x={args.final_body_x:.3f}m "
            f"backoff_after_drop={args.backoff_after_drop_m:.2f}m",
            flush=True,
        )
        return 0
    if args.confirm != "PIPER_THREE_OBJECT_MISSION":
        print(
            "Refusing live mission: --confirm PIPER_THREE_OBJECT_MISSION is required.",
            file=sys.stderr,
            flush=True,
        )
        return 2
    return PiperThreeObjectMission(args).run()


if __name__ == "__main__":
    raise SystemExit(main())

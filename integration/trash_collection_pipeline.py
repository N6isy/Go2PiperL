#!/usr/bin/env python3
"""Run D435i perception and the supervised Go2 trash-collection task pipeline."""

from __future__ import annotations

import argparse
import json
import os
import sys
import threading
import time
from dataclasses import replace
from pathlib import Path


INTEGRATION_DIR = Path(__file__).resolve().parent
REPO_ROOT = INTEGRATION_DIR.parent
NAVIGATION_DIR = REPO_ROOT / "navigation"
for source_path in (REPO_ROOT, NAVIGATION_DIR):
    if str(source_path) not in sys.path:
        sys.path.insert(0, str(source_path))

import cv2  # noqa: E402
import numpy as np  # noqa: E402
from integration.dashboard_telemetry import DashboardPublisher

from go2_navigation import (  # noqa: E402
    GarbageNavigationController,
    NavigationConfig,
    VelocityCommand,
)
from vision.perception_runtime import PerceptionRuntime  # noqa: E402
from vision.perception_runtime.app import save_snapshot  # noqa: E402
from vision.perception_runtime.config import load_config  # noqa: E402
from vision.perception_runtime.visualization import (  # noqa: E402
    colorize_depth,
    compose_view,
    draw_overlay,
)

from integration.adapters import (  # noqa: E402
    detection_summary,
    detections_to_navigation_frame,
    rgb_detections_with_bearing,
)
from integration.network_rgb_source import RtpJpegSource  # noqa: E402
from integration.network_rgbd_source import TcpRgbdSource  # noqa: E402
from integration.camera_mount import CameraMount  # noqa: E402
from integration.safety import SafetyConfig, SafetySupervisor  # noqa: E402
from integration.turn_clearance import visible_turn_clearances  # noqa: E402
from integration.sinks import (  # noqa: E402
    CompositeCommandSink,
    DryRunLogSink,
    UdpCommandSink,
)
from integration.pickup_watch_policy import has_pickup_target, MISSION_CLASSES, MissionTargetConfirmation  # noqa: E402
from integration.watch_camera_health import publish_health  # noqa: E402
from integration.watch_rgbd_recovery import read_observation_frame  # noqa: E402


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--config",
        type=Path,
        default=REPO_ROOT / "vision" / "configs" / "runtime.yaml",
    )
    parser.add_argument("--model", type=Path, default=None)
    parser.add_argument("--profile", choices=("dog", "arm"), default="dog")
    parser.add_argument(
        "--source",
        choices=("realsense", "network-rgb", "network-rgbd"),
        default="realsense",
        help="local aligned RealSense RGB-D or Go2-mounted RTP/JPEG RGB",
    )
    parser.add_argument("--network-port", type=int, default=5600)
    parser.add_argument("--network-width", type=int, default=640)
    parser.add_argument("--network-height", type=int, default=480)
    parser.add_argument(
        "--network-rgb-fx",
        type=float,
        default=615.0,
        help="approximate RGB focal length in pixels; replace after calibration",
    )
    parser.add_argument(
        "--rgb-only-forward-speed",
        type=float,
        default=0.0,
        help="candidate forward speed without depth; safe default is zero",
    )
    parser.add_argument("--rgbd-host", default="192.168.123.18")
    parser.add_argument("--rgbd-port", type=int, default=5601)
    parser.add_argument("--rgbd-timeout", type=float, default=5.0)
    parser.add_argument("--camera-forward-offset", type=float, default=0.179)
    parser.add_argument("--camera-lateral-offset", type=float, default=-0.009)
    parser.add_argument("--camera-height", type=float, default=0.420)
    parser.add_argument("--camera-pitch-down-deg", type=float, default=25.0)
    parser.add_argument(
        "--output",
        type=Path,
        default=INTEGRATION_DIR / "output" / "d435i_dry_run",
    )
    parser.add_argument("--view", choices=("split", "overlay", "depth"), default="split")
    parser.add_argument("--headless", action="store_true")
    parser.add_argument(
        "--display-backend",
        choices=("auto", "opencv", "tk"),
        default="auto",
        help="GUI backend; auto uses Tk when the installed OpenCV is headless",
    )
    parser.add_argument("--max-frames", type=int, default=0)
    parser.add_argument("--watch-target-class", default="")
    parser.add_argument("--watch-target-classes", nargs="+", choices=sorted(MISSION_CLASSES))
    parser.add_argument("--watch-result-file", type=Path)
    parser.add_argument(
        "--target-class",
        default="",
        help="only this detected class may become the active navigation target",
    )
    parser.add_argument("--watch-consecutive", type=int, default=3)
    parser.add_argument("--watch-timeout", type=float, default=180.0)
    parser.add_argument(
        "--save-every",
        type=int,
        default=10,
        help="overwrite latest_visualization.jpg every N frames; zero disables it",
    )
    parser.add_argument("--show-rejected", action="store_true", default=True)
    parser.add_argument("--perception-timeout", type=float, default=2.0)
    parser.add_argument("--max-forward", type=float, default=0.60)
    parser.add_argument("--max-lateral", type=float, default=0.60)
    parser.add_argument("--max-yaw-rate", type=float, default=0.90)
    parser.add_argument(
        "--console-interval",
        type=float,
        default=1.0,
        help="seconds between terminal summaries; zero prints every frame",
    )
    parser.add_argument("--command-udp-host", default="127.0.0.1")
    parser.add_argument("--command-udp-port", type=int, default=0)
    parser.add_argument(
        "--enable-motion-output",
        action="store_true",
        help="send supervised commands to the UDP ROS gateway",
    )
    parser.add_argument(
        "--motion-mode",
        choices=("rotate-only", "forward-only", "follow"),
        default="follow",
        help="final live-output axes; dry-run candidate commands are unaffected",
    )
    parser.add_argument(
        "--continuous-follow",
        action="store_true",
        help="hold near the target and resume when it moves away",
    )
    args = parser.parse_args()
    if os.environ.get("GO2_TASK_DASHBOARD") == "1":
        args.headless = True
    if args.max_frames < 0 or args.save_every < 0:
        parser.error("--max-frames/--save-every must be zero or positive")
    if args.rgb_only_forward_speed < 0.0:
        parser.error("--rgb-only-forward-speed must be zero or positive")
    if args.enable_motion_output and not (1 <= args.command_udp_port <= 65535):
        parser.error("motion output requires --command-udp-port in 1..65535")
    if args.command_udp_port and not args.enable_motion_output:
        parser.error("--command-udp-port requires --enable-motion-output")
    if args.watch_target_classes:
        if args.watch_target_class:
            parser.error("choose one target-watch option, not both")
        args.watch_target_class = ",".join(args.watch_target_classes)
    if args.watch_result_file and not args.watch_target_class:
        parser.error("--watch-result-file requires a target-watch option")
    if args.watch_target_class:
        if args.enable_motion_output or args.source != "network-rgbd":
            parser.error("target watch requires read-only network RGB-D mode")
        if args.watch_consecutive < 1 or args.watch_timeout <= 0.0:
            parser.error("target-watch confirmation and timeout must be positive")
    return args


def opencv_gui_available() -> bool:
    """Return whether this OpenCV build includes a usable HighGUI backend."""
    if not os.environ.get("DISPLAY") and not os.environ.get("WAYLAND_DISPLAY"):
        return False
    for line in cv2.getBuildInformation().splitlines():
        if line.strip().startswith("GUI:"):
            return line.split(":", 1)[1].strip().upper() != "NONE"
    return False


class TkDisplay:
    """Small Tk/Pillow image window that does not depend on OpenCV HighGUI."""

    def __init__(self, title: str):
        import tkinter as tk
        from PIL import Image, ImageTk

        self._tk = tk
        self._Image = Image
        self._ImageTk = ImageTk
        self._root = tk.Tk()
        self._root.title(title)
        self._label = tk.Label(self._root, background="black")
        self._label.pack(fill=tk.BOTH, expand=True)
        self._photo = None
        self._pending_keys: list[int] = []
        self._root.protocol("WM_DELETE_WINDOW", lambda: self._pending_keys.append(ord("q")))
        self._root.bind("<Key>", self._on_key)
        self._root.focus_force()

    def _on_key(self, event) -> None:
        if event.keysym == "Escape":
            self._pending_keys.append(27)
        elif event.char:
            self._pending_keys.append(ord(event.char.lower()))

    def show(self, canvas) -> None:
        rgb = cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB)
        image = self._Image.fromarray(rgb)
        self._photo = self._ImageTk.PhotoImage(image=image)
        self._label.configure(image=self._photo)
        self._root.update_idletasks()
        self._root.update()

    def pop_key(self) -> int:
        return self._pending_keys.pop(0) if self._pending_keys else 255

    def close(self) -> None:
        try:
            self._root.destroy()
        except self._tk.TclError:
            pass


def add_dry_run_banner(
    canvas, supervised, inference_s: float, *, motion_output_enabled: bool = False
):
    output = canvas.copy()
    cv2.rectangle(output, (0, 0), (output.shape[1], 78), (0, 0, 0), -1)
    cv2.putText(
        output,
        (
            "LIVE FOLLOW - ROBOT COMMAND OUTPUT ENABLED"
            if motion_output_enabled
            else "DRY-RUN ONLY - NO ROBOT COMMAND IS PUBLISHED"
        ),
        (16, 30),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.72,
        (0, 220, 255),
        2,
        cv2.LINE_AA,
    )
    command = supervised.command
    detail = (
        f"state={supervised.navigation_state}  target={supervised.active_target_class or '-'}  "
        f"cmd=({command.forward_mps:+.3f}, {command.lateral_mps:+.3f}, "
        f"{command.yaw_rate_rps:+.3f})  inference={inference_s:.3f}s"
    )
    if supervised.stop_requested:
        detail += f"  STOP={supervised.stop_reason}"
    cv2.putText(
        output,
        detail,
        (16, 61),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.52,
        (255, 255, 255),
        1,
        cv2.LINE_AA,
    )
    return output


def start_watchdog(
    supervisor: SafetySupervisor,
    sink,
    stop_event: threading.Event,
    frame_counter: list[int],
) -> threading.Thread:
    def monitor() -> None:
        period = min(0.10, supervisor.config.perception_timeout_s / 4.0)
        while not stop_event.wait(period):
            reason = supervisor.poll_timeout()
            if reason is not None:
                sink.stop(reason, frame_index=frame_counter[0])

    thread = threading.Thread(target=monitor, name="dry-run-safety-watchdog", daemon=True)
    thread.start()
    return thread


def warm_up_perception(runtime):
    """Initialize inference before opening the relay or arming the watchdog.

    Synthetic results are discarded and never enter target confirmation.
    This avoids leaving an unread TCP stream during first-use GPU setup.
    """
    started = time.monotonic()
    for _ in range(2):
        runtime.segmenter.predict(np.zeros((480, 640, 3), dtype=np.uint8))
    print(f"PERCEPTION WARMUP COMPLETE: {time.monotonic()-started:.3f}s; no target or motion output", flush=True)


def main() -> int:
    args = parse_args()
    perception_config = load_config(args.config, args.profile)
    runtime = PerceptionRuntime(args.config, args.profile, args.model)
    warm_up_perception(runtime)
    camera_mount = CameraMount(
        forward_offset_m=args.camera_forward_offset,
        lateral_offset_m=args.camera_lateral_offset,
        height_m=args.camera_height,
        pitch_down_deg=args.camera_pitch_down_deg,
    )
    controller = GarbageNavigationController(
        NavigationConfig(
            rgb_only_forward_speed_mps=args.rgb_only_forward_speed,
            # A depth-capable stream must never interpret a transient stereo
            # hole as proof that the robot has reached the target.
            allow_rgb_only_completion=args.source == "network-rgb",
            continuous_follow=args.continuous_follow,
        )
    )
    supervisor = SafetySupervisor(
        SafetyConfig(
            max_abs_forward_mps=args.max_forward,
            max_abs_lateral_mps=args.max_lateral,
            max_abs_yaw_rate_rps=args.max_yaw_rate,
            perception_timeout_s=args.perception_timeout,
        )
    )
    log_sink = DryRunLogSink(
        args.output,
        console_interval_s=args.console_interval,
        console_prefix="[LIVE]" if args.enable_motion_output else "[DRY-RUN]",
    )
    udp_sink = None
    if args.enable_motion_output:
        udp_sink = UdpCommandSink(args.command_udp_host, args.command_udp_port)
        sink = CompositeCommandSink(log_sink, udp_sink)
    else:
        sink = log_sink
    if args.source == "network-rgb":
        camera = RtpJpegSource(
            port=args.network_port,
            width=args.network_width,
            height=args.network_height,
            fx=args.network_rgb_fx,
        )
    elif args.source == "network-rgbd":
        camera = TcpRgbdSource(
            host=args.rgbd_host,
            port=args.rgbd_port,
            timeout_s=args.rgbd_timeout,
        )
    else:
        # Keep pyrealsense2 optional for the network-only deployment path.
        from vision.perception_runtime.realsense_source import RealSenseSource

        camera = RealSenseSource(perception_config["camera"])
    stop_event = threading.Event()
    frame_counter = [0]
    watchdog = start_watchdog(supervisor, sink, stop_event, frame_counter)
    view_mode = args.view
    show_rejected = args.show_rejected
    display_backend = "headless" if args.headless else args.display_backend
    if display_backend == "auto":
        display_backend = "opencv" if opencv_gui_available() else "tk"
    tk_display = None
    if display_backend == "tk":
        try:
            tk_display = TkDisplay(
                "Go2 Trash Collection - Live"
                if args.enable_motion_output
                else "Go2 Trash Collection - Validation"
            )
            print("Display: Tk/Pillow GUI (OpenCV HighGUI is not required)")
        except Exception as error:
            print(f"[WARN] Tk GUI is unavailable ({error}); continuing headless.")
            display_backend = "headless"
    display_fallback_reported = False
    fps = 0.0
    last_loop_time = time.perf_counter()
    last_frame = None
    last_canvas = None
    last_detections = []
    dashboard = DashboardPublisher()

    log_sink.write_manifest(
        {
            "mode": (
                "supervised_udp_motion_output"
                if args.enable_motion_output
                else "dry_run_no_actuation"
            ),
            "robot_commands_published": args.enable_motion_output,
            "config": str(Path(args.config).resolve()),
            "model": str(runtime.model_path),
            "profile": args.profile,
            "camera_source": args.source,
            "aligned_depth_available": args.source in ("realsense", "network-rgbd"),
            "rgb_only_forward_speed_mps": args.rgb_only_forward_speed,
            "post_center_task": {
                "enabled_by_gateway": args.enable_motion_output,
                "note": (
                    "gateway chooses a visible-clear turn side, verifies the "
                    "90-degree turn by odometry, then coordinates lie/pick/stand"
                ),
            },
            "safety": {
                "perception_timeout_s": args.perception_timeout,
                "max_abs_forward_mps": args.max_forward,
                "max_abs_lateral_mps": args.max_lateral,
                "max_abs_yaw_rate_rps": args.max_yaw_rate,
            },
        }
    )

    print("=" * 72)
    print(
        "D435i trash-collection LIVE FOLLOW"
        if args.enable_motion_output
        else "D435i trash-collection RGB-D VALIDATION"
    )
    if args.enable_motion_output:
        print(
            "WARNING: supervised commands are sent to UDP gateway "
            f"{args.command_udp_host}:{args.command_udp_port}"
        )
    else:
        print("This program has no ROS 2, Unitree SDK, policy, or robot command output.")
    print(f"Model: {runtime.model_path}")
    print(f"Logs: {log_sink.output_dir}")
    print("Keys: Q/Esc quit, S save snapshot, D view, R rejected, C clear safety")
    print("=" * 72)

    exit_code = 0
    watch_count = 0
    watch_succeeded = False
    watch_started = time.monotonic()
    watch_last_processed = None
    watch_last_timestamp = None
    mission_confirmation = (MissionTargetConfirmation(
        frozenset(args.watch_target_classes), args.watch_consecutive
    ) if args.watch_target_classes else None)
    try:
        # Watch-only startup may recover before Nav2 is allowed to start.
        # Active visual motion never gets this retry behavior.
        if args.watch_result_file:
            publish_health(args.watch_result_file, False)
        watch_recovery = bool(args.watch_target_class and not args.enable_motion_output
                              and args.source == 'network-rgbd')
        if not watch_recovery:
            camera.start()
        print(f"Camera: {camera.device_name}; serial: {camera.serial_number}")
        if args.source == "network-rgb":
            print(
                "Mode: network RGB only; distance is unknown and forward candidate "
                f"speed is {args.rgb_only_forward_speed:.3f} m/s"
            )
        elif args.source == "network-rgbd":
            print(
                "Mode: Orin-aligned network RGB-D; distance filtering and "
                "depth-based approach are enabled"
            )
        while True:
            def watch_disconnected(error):
                nonlocal watch_count, mission_confirmation
                if args.watch_result_file:
                    publish_health(args.watch_result_file, False)
                watch_count = 0
                if mission_confirmation:
                    mission_confirmation = MissionTargetConfirmation(
                        frozenset(args.watch_target_classes), args.watch_consecutive)
                print(f'[WARN] WATCH RGB-D disconnected; retrying without motion output: {error}', flush=True)
            if watch_recovery:
                frame = read_observation_frame(camera, watch_disconnected,
                    watch_deadline=watch_started + args.watch_timeout)
            else:
                frame = camera.read()
            inference_start = time.perf_counter()
            if args.source == "network-rgb":
                detections = rgb_detections_with_bearing(
                    runtime.segmenter.predict(frame.color_bgr),
                    intrinsics=frame.intrinsics,
                    minimum_mask_pixels=int(
                        perception_config["profile"]["minimum_mask_pixels"]
                    ),
                )
            else:
                detections = runtime.process(
                    frame.color_bgr, frame.aligned_depth_m, frame.intrinsics
                )
            inference_s = time.perf_counter() - inference_start
            now = time.monotonic()
            if args.watch_target_class and not args.enable_motion_output:
                timeout = supervisor.config.perception_timeout_s
                continuous = (watch_last_processed is not None
                              and now - watch_last_processed <= timeout
                              and watch_last_timestamp is not None
                              and frame.timestamp_ms > watch_last_timestamp)
                if not continuous or inference_s > timeout:
                    watch_count = 0
                    controller.reset()
                    if mission_confirmation:
                        mission_confirmation = MissionTargetConfirmation(
                            frozenset(args.watch_target_classes), args.watch_consecutive)
                duplicate = (watch_last_timestamp is not None
                             and frame.timestamp_ms <= watch_last_timestamp)
                watch_last_processed, watch_last_timestamp = now, frame.timestamp_ms
                if duplicate or inference_s > timeout:
                    if args.watch_result_file:
                        publish_health(args.watch_result_file, False)
                    if now - watch_started > args.watch_timeout:
                        exit_code = 4
                        break
                    continue
                supervisor.recover_readonly_timeout(now, motion_enabled=args.enable_motion_output)
            supervisor.note_perception(now)
            navigation_frame = detections_to_navigation_frame(
                (
                    item for item in detections
                    if not args.target_class or item.class_name == args.target_class
                ),
                timestamp_s=now,
                camera_mount=(
                    camera_mount if args.source == "network-rgbd" else None
                ),
            )
            decision = controller.update(navigation_frame)
            if args.watch_target_class and not args.enable_motion_output:
                # Watcher confirms objects, not navigation completion. Its dry
                # controller reaching a target must not terminate observation.
                decision = replace(decision, completion=None)
            supervised = supervisor.supervise(decision)
            if args.watch_result_file:
                publish_health(args.watch_result_file, not supervisor.stop_latched)
            if args.enable_motion_output:
                command = supervised.command
                if args.motion_mode == "rotate-only":
                    command = VelocityCommand(
                        yaw_rate_rps=command.yaw_rate_rps
                    )
                elif args.motion_mode == "forward-only":
                    command = VelocityCommand(
                        forward_mps=command.forward_mps
                    )
                supervised = replace(supervised, command=command)
            frame_counter[0] += 1

            record = supervised.to_dict()
            turn_clearance = (
                visible_turn_clearances(
                    frame.aligned_depth_m,
                    intrinsics=frame.intrinsics,
                    camera_mount=camera_mount,
                )
                if args.source != "network-rgb"
                else {"left_m": None, "right_m": None}
            )
            record.update(
                {
                    "event": "decision",
                    "frame_index": frame_counter[0],
                    "camera_timestamp_ms": frame.timestamp_ms,
                    "inference_s": inference_s,
                    "detections": [detection_summary(item) for item in detections],
                    "visible_turn_clearance": turn_clearance,
                }
            )
            for detection_record, detection in zip(record["detections"], detections):
                if detection.position_camera_m is None:
                    detection_record["forward_from_camera_m"] = None
                    detection_record["position_body_m"] = None
                    continue
                position_body = camera_mount.optical_to_body(
                    detection.position_camera_m
                )
                detection_record["forward_from_camera_m"] = (
                    camera_mount.forward_from_camera(detection.position_camera_m)
                )
                detection_record["position_body_m"] = list(position_body)
            record["active_target_position_body_m"] = None
            active_target_id = record.get("active_target_id")
            for detection_record in record["detections"]:
                if (
                    active_target_id is not None
                    and detection_record.get("accepted", False)
                    and int(detection_record.get("instance_id", -1))
                    == int(active_target_id)
                    and detection_record.get("position_body_m") is not None
                ):
                    record["active_target_position_body_m"] = list(
                        detection_record["position_body_m"]
                    )
                    break
            sink.send(record)
            dashboard.publish({
                'kind': 'trash', 'frame_id': getattr(frame, 'frame_id', frame_counter[0]),
                'camera_timestamp_ms': frame.timestamp_ms,
                'width': frame.color_bgr.shape[1], 'height': frame.color_bgr.shape[0],
                'state': record.get('navigation_state', 'search'), 'inference_s': inference_s,
                'detections': [{**item, 'bbox_xyxy': list(detection.bbox_xyxy)}
                               for item, detection in zip(record['detections'], detections)],
            })
            if args.watch_target_class:
                if supervisor.stop_latched:
                    raise RuntimeError(f'target watcher stopped: {supervisor.stop_reason}')
                selected_class = (mission_confirmation.observe(
                    record["detections"], frame.timestamp_ms
                ) if mission_confirmation else None)
                if mission_confirmation:
                    watch_count = mission_confirmation.count
                elif has_pickup_target(record["detections"], args.watch_target_class):
                    watch_count += 1
                else:
                    watch_count = 0
                if selected_class or (not mission_confirmation and watch_count >= args.watch_consecutive):
                    watch_succeeded = True
                    selected_class = selected_class or args.watch_target_class
                    if args.watch_result_file:
                        args.watch_result_file.parent.mkdir(parents=True, exist_ok=True)
                        temporary = args.watch_result_file.with_suffix(".tmp")
                        temporary.write_text(json.dumps({"class_name": selected_class,
                            "confirmed_frames": watch_count, "motion_output": False}) + "\n")
                        temporary.replace(args.watch_result_file)
                    print(
                        f"PICKUP TARGET WATCH READY: class={selected_class} "
                        f"frames={watch_count}; no motion command was published",
                        flush=True,
                    )
                    break
                if time.monotonic() - watch_started > args.watch_timeout:
                    print("PICKUP TARGET WATCH TIMEOUT: no verified target", flush=True)
                    exit_code = 4
                    break
            if udp_sink is not None and udp_sink.consume_reset_requested():
                controller.reset()
                print(
                    "[LIVE] Turn/lie/pick/stand cycle complete; old target "
                    "released, returning to search",
                    flush=True,
                )

            loop_now = time.perf_counter()
            instantaneous_fps = 1.0 / max(loop_now - last_loop_time, 1.0e-6)
            fps = instantaneous_fps if fps == 0.0 else 0.85 * fps + 0.15 * instantaneous_fps
            last_loop_time = loop_now
            overlay = draw_overlay(
                frame.color_bgr,
                detections,
                runtime.profile_name,
                fps,
                show_rejected,
            )
            for detection in detections:
                if detection.position_camera_m is None:
                    continue
                forward = camera_mount.forward_from_camera(
                    detection.position_camera_m
                )
                body_forward = forward + camera_mount.forward_offset_m
                x1, y1, _, _ = detection.bbox_xyxy
                cv2.putText(
                    overlay,
                    f"Fcam={forward:.2f}m  Bx={body_forward:.2f}m",
                    (x1, max(58, y1 - 47)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.43,
                    (255, 255, 255),
                    1,
                    cv2.LINE_AA,
                )
            depth_color = colorize_depth(
                frame.aligned_depth_m,
                float(perception_config["visualization"]["depth_colormap_max_m"]),
                detections,
            )
            canvas = compose_view(
                overlay,
                depth_color,
                view_mode,
                int(perception_config["visualization"]["display_width"]),
            )
            canvas = add_dry_run_banner(
                canvas,
                supervised,
                inference_s,
                motion_output_enabled=args.enable_motion_output,
            )
            last_frame, last_canvas, last_detections = frame, canvas, detections

            if args.save_every and frame_counter[0] % args.save_every == 0:
                cv2.imwrite(
                    str(log_sink.output_dir / "latest_visualization.jpg"), canvas
                )

            if display_backend == "opencv":
                try:
                    cv2.imshow(
                        (
                            "Go2 Trash Collection - Live"
                            if args.enable_motion_output
                            else "Go2 Trash Collection - Validation"
                        ),
                        canvas,
                    )
                except cv2.error as error:
                    if "function is not implemented" not in str(error):
                        raise
                    display_backend = "headless"
                    if not display_fallback_reported:
                        display_fallback_reported = True
                        print(
                            "[WARN] OpenCV GUI is unavailable; continuing headless. "
                            f"Latest image: {log_sink.output_dir / 'latest_visualization.jpg'}",
                            flush=True,
                        )

            if display_backend == "tk" and tk_display is not None:
                try:
                    tk_display.show(canvas)
                    key = tk_display.pop_key()
                except Exception as error:
                    print(f"[WARN] Tk GUI closed ({error}); continuing headless.")
                    tk_display.close()
                    tk_display = None
                    display_backend = "headless"
                    key = 255
            elif display_backend == "opencv":
                key = cv2.waitKey(1) & 0xFF
            else:
                key = 255

            if display_backend != "headless":
                if key in (ord("q"), 27):
                    supervisor.request_stop("operator_quit")
                    break
                if key == ord("s"):
                    target = save_snapshot(
                        log_sink.output_dir / "snapshots", frame, canvas, detections
                    )
                    print(f"Saved snapshot: {target}")
                elif key == ord("d"):
                    view_mode = {
                        "split": "overlay",
                        "overlay": "depth",
                        "depth": "split",
                    }[view_mode]
                elif key == ord("r"):
                    show_rejected = not show_rejected
                elif key == ord("c"):
                    supervisor.reset()
                    controller.reset()
                    print("[PIPELINE] Safety latch and navigation session reset")

            if args.max_frames and frame_counter[0] >= args.max_frames:
                supervisor.request_stop("max_frames_reached")
                break
            if args.enable_motion_output and supervised.stop_requested:
                print(
                    "[LIVE] Stop latched; exiting. Restart both live processes "
                    "for a new motion session.",
                    flush=True,
                )
                break
    except KeyboardInterrupt:
        supervisor.request_stop("keyboard_interrupt")
    except Exception as error:
        supervisor.request_stop(f"pipeline_error:{type(error).__name__}:{error}")
        print(f"[ERROR] {type(error).__name__}: {error}", file=sys.stderr)
        exit_code = 2
    finally:
        if args.watch_result_file and not watch_succeeded:
            publish_health(args.watch_result_file, False)
        if args.watch_target_class and not watch_succeeded and exit_code == 0:
            exit_code = 4
        reason = supervisor.stop_reason or "dry_run_shutdown"
        sink.stop(reason, frame_index=frame_counter[0])
        stop_event.set()
        watchdog.join(timeout=1.0)
        camera.stop()
        if tk_display is not None:
            tk_display.close()
        if display_backend == "opencv":
            try:
                cv2.destroyAllWindows()
            except cv2.error:
                pass
        if last_frame is not None and last_canvas is not None:
            cv2.imwrite(
                str(log_sink.output_dir / "last_visualization.jpg"), last_canvas
            )
            summary_path = log_sink.output_dir / "summary.json"
            summary_path.write_text(
                json.dumps(
                    {
                        "frames": frame_counter[0],
                        "last_detection_count": len(last_detections),
                        "stop_reason": reason,
                    },
                    ensure_ascii=False,
                    indent=2,
                ),
                encoding="utf-8",
            )
        if udp_sink is not None:
            udp_sink.close()
        print(f"Pipeline finished. Logs: {log_sink.output_dir}")
    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())

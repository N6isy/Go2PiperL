#!/usr/bin/env python3
"""Display and log front RGB-D yellow-basket observations without motion."""

from __future__ import annotations

import argparse
from collections import deque
import json
from pathlib import Path
import time

import cv2
import numpy as np

from basket_rgbd_detector import YellowBasketDetector, draw_basket_overlay
from network_rgbd_source import TcpRgbdSource


class TkDisplay:
    """Tk/Pillow live view for OpenCV builds without HighGUI."""

    def __init__(
        self, title: str = "Go2 front RGB-D - yellow basket (NO MOTION)"
    ) -> None:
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
        self._root.protocol(
            "WM_DELETE_WINDOW", lambda: self._pending_keys.append(ord("q"))
        )
        self._root.bind("<Key>", self._on_key)
        self._root.focus_force()

    def _on_key(self, event) -> None:
        if event.keysym == "Escape":
            self._pending_keys.append(27)
        elif event.char:
            self._pending_keys.append(ord(event.char.lower()))

    def show(self, canvas: np.ndarray) -> int:
        rgb = cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB)
        self._photo = self._ImageTk.PhotoImage(image=self._Image.fromarray(rgb))
        self._label.configure(image=self._photo)
        self._root.update_idletasks()
        self._root.update()
        return self._pending_keys.pop(0) if self._pending_keys else 255

    def close(self) -> None:
        try:
            self._root.destroy()
        except self._tk.TclError:
            pass


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="192.168.123.18")
    parser.add_argument("--port", type=int, default=5601)
    parser.add_argument("--timeout", type=float, default=5.0)
    parser.add_argument("--stable-frames", type=int, default=8)
    parser.add_argument("--save-every", type=int, default=10)
    parser.add_argument("--headless", action="store_true")
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("output/yellow_basket_rgbd_validation"),
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    run_dir = args.output / time.strftime("%Y%m%d_%H%M%S")
    run_dir.mkdir(parents=True, exist_ok=True)
    log_path = run_dir / "observations.jsonl"
    detector = YellowBasketDetector()
    source = TcpRgbdSource(host=args.host, port=args.port, timeout_s=args.timeout)
    display = None if args.headless else TkDisplay()
    history: deque[tuple[float, float]] = deque(maxlen=max(args.stable_frames, 1))
    print("YELLOW BASKET RGB-D VALIDATION")
    print("OBSERVE ONLY: this program has no robot-command output")
    print(f"Output: {run_dir}")
    print("Press Q or Esc to stop; press S to save the current frame")
    source.start()
    frame_count = 0
    try:
        with log_path.open("a", encoding="utf-8") as log_file:
            while True:
                frame = source.read()
                frame_count += 1
                observation = detector.detect(
                    frame.color_bgr, frame.aligned_depth_m, frame.intrinsics
                )
                record: dict[str, object] = {
                    "frame_id": frame.frame_id,
                    "timestamp_ms": frame.timestamp_ms,
                    "detected": observation is not None,
                }
                if observation is None:
                    history.clear()
                else:
                    history.append((observation.depth_m, observation.bearing_deg))
                    depths = np.array([item[0] for item in history])
                    bearings = np.array([item[1] for item in history])
                    stable = (
                        len(history) == history.maxlen
                        and (not observation.clipped or observation.fills_lateral_view)
                        and float(np.std(depths)) <= 0.035
                        and float(np.std(bearings)) <= 1.5
                    )
                    record.update({
                        "bbox_xyxy": list(observation.bbox_xyxy),
                        "center_pixel": list(observation.center_pixel),
                        "depth_m": observation.depth_m,
                        "depth_spread_m": observation.depth_spread_m,
                        "bearing_deg": observation.bearing_deg,
                        "position_camera_m": list(observation.position_camera_m),
                        "confidence": observation.confidence,
                        "clipped": observation.clipped,
                        "stable": stable,
                    })
                    if frame_count % 5 == 0 or stable:
                        print(
                            "frame=%d basket depth=%.3fm bearing=%+.2fdeg "
                            "history=%d/%d stable=%s"
                            % (
                                frame.frame_id,
                                observation.depth_m,
                                observation.bearing_deg,
                                len(history), history.maxlen, stable,
                            )
                        )
                log_file.write(json.dumps(record, ensure_ascii=False) + "\n")
                log_file.flush()
                overlay = draw_basket_overlay(frame.color_bgr, observation)
                if args.save_every > 0 and (
                    frame_count == 1 or frame_count % args.save_every == 0
                ):
                    cv2.imwrite(
                        str(run_dir / f"diagnostic_{frame.frame_id:06d}.png"),
                        overlay,
                    )
                key = -1
                if display is not None:
                    key = display.show(overlay)
                if key in (27, ord("q"), ord("Q")):
                    break
                if key in (ord("s"), ord("S")):
                    target = run_dir / f"basket_{frame.frame_id:06d}.png"
                    cv2.imwrite(str(target), overlay)
                    print(f"Saved {target}")
    except KeyboardInterrupt:
        pass
    finally:
        source.stop()
        if display is not None:
            display.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

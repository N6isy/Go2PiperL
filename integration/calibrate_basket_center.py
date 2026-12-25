#!/usr/bin/env python3
"""纯只读、零运动的黄色篮子地图中心坐标标定脚本。

机器狗原地静止面向黄色篮子（无需移动，不发布任何 Sport 指令），本脚本同步读取
``TF map->base`` 位姿与前视 D435i 黄篮检测结果（8 帧中位数），投影得到黄色篮子中心在
``map`` 坐标系中的精确 ``(x_m, y_m)``；传入 ``--write`` 时无损更新
``config/real_mission.local.yaml`` 中的 ``drop_zone.basket_center`` 坐标。
"""

from __future__ import annotations

import argparse
import math
import os
from pathlib import Path
import re
import statistics
import time

from basket_approach_zone import project_basket_center_from_rgbd
from face_basket_in_place import yaw_from_quaternion


def update_basket_center_yaml_text(yaml_text: str, x_m: float, y_m: float) -> str:
    """无损替换 YAML 文本中 basket_center 块内的 x_m / y_m，保留原有全部注释与缩进。"""
    pattern = re.compile(
        r"(^[ \t]*basket_center:\s*\n(?:[ \t]+[^\n]*\n)*?[ \t]+x_m:\s*)([-+]?\d+(?:\.\d+)?)(\s*\n"
        r"[ \t]+y_m:\s*)([-+]?\d+(?:\.\d+)?)",
        re.MULTILINE,
    )
    match = pattern.search(yaml_text)
    if match is None:
        raise ValueError("Could not locate drop_zone.basket_center x_m/y_m block in YAML.")
    replacement = f"{match.group(1)}{x_m:.3f}{match.group(3)}{y_m:.3f}"
    return yaml_text[:match.start()] + replacement + yaml_text[match.end():]


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--config",
        type=Path,
        default=Path(__file__).resolve().parent / "config" / "real_mission.local.yaml",
    )
    parser.add_argument("--host", default=os.environ.get("GO2_RGBD_HOST", "192.168.123.117"))
    parser.add_argument("--port", type=int, default=5601)
    parser.add_argument("--samples", type=int, default=8)
    parser.add_argument("--timeout", type=float, default=15.0)
    parser.add_argument("--camera-offset-x", type=float, default=0.28)
    parser.add_argument("--basket-half-depth", type=float, default=0.20)
    parser.add_argument("--write", action="store_true", help="将标定结果写入 config/real_mission.local.yaml")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    import rclpy
    from rclpy.duration import Duration
    from rclpy.node import Node
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformListener

    from basket_rgbd_detector import YellowBasketDetector
    from network_rgbd_source import TcpRgbdSource

    rclpy.init()
    node = Node("go2_calibrate_basket_center_readonly")
    tf_buffer = Buffer()
    _tf_listener = TransformListener(tf_buffer, node)

    source = TcpRgbdSource(host=args.host, port=args.port, timeout_s=2.5)
    detector = YellowBasketDetector()

    xs: list[float] = []
    ys: list[float] = []
    depths: list[float] = []
    bearings: list[float] = []

    try:
        source.start()
        deadline = time.monotonic() + float(args.timeout)
        print(
            f"Read-only basket calibration started (0 motion): waiting for {args.samples} "
            "valid TF map->base + full yellow-basket frames...",
            flush=True,
        )
        while rclpy.ok() and time.monotonic() < deadline and len(xs) < args.samples:
            rclpy.spin_once(node, timeout_sec=0.05)
            try:
                tf = tf_buffer.lookup_transform(
                    "map", "base", Time(), timeout=Duration(seconds=0.05)
                )
            except Exception:
                continue
            stamp_ns = Time.from_msg(tf.header.stamp).nanoseconds
            age_s = (node.get_clock().now().nanoseconds - stamp_ns) / 1.0e9
            if stamp_ns <= 0 or age_s < -0.5 or age_s > 1.5:
                continue
            try:
                frame = source.read()
            except Exception:
                continue
            obs = detector.detect(frame.color_bgr, frame.aligned_depth_m, frame.intrinsics)
            if obs is None or obs.narrow_side_fragment or obs.confidence < 0.70:
                continue
            if not (0.20 <= obs.near_depth_m <= 2.20):
                continue
            t = tf.transform.translation
            q = tf.transform.rotation
            yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
            bx, by = project_basket_center_from_rgbd(
                (float(t.x), float(t.y), yaw),
                float(obs.near_depth_m),
                float(obs.bearing_deg),
                camera_offset_x_m=float(args.camera_offset_x),
                basket_half_depth_m=float(args.basket_half_depth),
            )
            xs.append(bx)
            ys.append(by)
            depths.append(float(obs.near_depth_m))
            bearings.append(float(obs.bearing_deg))
            print(
                f"  sample {len(xs)}/{args.samples}: robot=({t.x:.3f},{t.y:.3f},{math.degrees(yaw):+.1f}deg) "
                f"basket_rgbd=(near={obs.near_depth_m:.3f}m, bearing={obs.bearing_deg:+.1f}deg) "
                f"-> map_center=({bx:.3f}, {by:.3f})",
                flush=True,
            )

        if len(xs) < args.samples:
            print(
                f"CALIBRATION INCOMPLETE: collected only {len(xs)}/{args.samples} samples "
                "(check localization TF and ensure the yellow basket is clearly visible in front RGB-D).",
                flush=True,
            )
            return 3

        med_x = statistics.median(xs)
        med_y = statistics.median(ys)
        span_x = max(xs) - min(xs)
        span_y = max(ys) - min(ys)
        print(
            f"CALIBRATED BASKET CENTER (median of {len(xs)} frames): "
            f"x_m={med_x:.3f}, y_m={med_y:.3f} "
            f"(span_x={span_x:.3f}m, span_y={span_y:.3f}m, "
            f"median_near={statistics.median(depths):.3f}m, median_bearing={statistics.median(bearings):+.1f}deg)",
            flush=True,
        )
        if args.write:
            raw = args.config.read_text(encoding="utf-8")
            updated = update_basket_center_yaml_text(raw, med_x, med_y)
            args.config.write_text(updated, encoding="utf-8")
            print(f"UPDATED CONFIG: {args.config} -> basket_center=({med_x:.3f}, {med_y:.3f})", flush=True)
        else:
            print("DRY-RUN ONLY: pass --write to save into config/real_mission.local.yaml", flush=True)
        return 0
    finally:
        source.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())

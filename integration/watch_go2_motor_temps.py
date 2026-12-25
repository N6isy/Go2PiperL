#!/usr/bin/env python3
"""只读监测 Unitree Go2 四足 12 路腿部电机温度、估计力矩与电池状态（不发布任何运动指令）。"""

from __future__ import annotations

import argparse
import os
from pathlib import Path
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from unitree_go.msg import LowState

# Unitree Go2 12 路腿部电机标准索引映射
LEG_GROUPS = (
    ("FR 右前", ((0, "髋Hip"), (1, "大腿Thigh"), (2, "小腿Calf"))),
    ("FL 左前", ((3, "髋Hip"), (4, "大腿Thigh"), (5, "小腿Calf"))),
    ("RR 右后", ((6, "髋Hip"), (7, "大腿Thigh"), (8, "小腿Calf"))),
    ("RL 左后", ((9, "髋Hip"), (10, "大腿Thigh"), (11, "小腿Calf"))),
)


def format_temp_report(msg: LowState, source_topic: str, warn_c: int, danger_c: int) -> str:
    motors = list(getattr(msg, "motor_state", []))
    lines = [
        f"[{time.strftime('%H:%M:%S')}] Go2 电机温度监测（来源：{source_topic}）",
        "-" * 66,
    ]
    max_temp = -999
    max_label = "未知"
    for leg_name, joints in LEG_GROUPS:
        parts = []
        for idx, jname in joints:
            if idx < len(motors):
                m = motors[idx]
                t = int(getattr(m, "temperature", 0))
                tau = float(getattr(m, "tau_est", 0.0))
                flag = "!!" if t >= danger_c else ("!" if t >= warn_c else "")
                parts.append(f"{jname}:{t:2d}°C{flag}({tau:+4.1f}Nm)")
                if t > max_temp:
                    max_temp = t
                    max_label = f"{leg_name}-{jname}(M{idx})"
            else:
                parts.append(f"{jname}:N/A")
        lines.append(f"  {leg_name:<8} | " + "  ".join(parts))

    bms = getattr(msg, "bms_state", None)
    bms_info = ""
    if bms is not None:
        soc = getattr(bms, "soc", None)
        bq_ntc = list(getattr(bms, "bq_ntc", []))
        mcu_ntc = list(getattr(bms, "mcu_ntc", []))
        temps = [int(v) for v in (bq_ntc + mcu_ntc) if v is not None]
        ntc_str = f" 电池温度:{max(temps)}°C" if temps else ""
        if soc is not None:
            bms_info = f" | 电量:{int(soc)}%{ntc_str}"

    ntc1 = getattr(msg, "temperature_ntc1", None)
    ntc2 = getattr(msg, "temperature_ntc2", None)
    board_str = (
        f" | 主板NTC:{int(ntc1)}/{int(ntc2)}°C"
        if ntc1 is not None and ntc2 is not None
        else ""
    )

    if max_temp >= danger_c:
        status = f"【高温预警 >= {danger_c}°C：请立即卧倒或关机散热！】"
    elif max_temp >= warn_c:
        status = f"【偏高提示 >= {warn_c}°C：建议尽快卧倒散热】"
    else:
        status = "【温度正常】"

    lines.append("-" * 66)
    lines.append(f"  最高温: {max_temp}°C ({max_label}){bms_info}{board_str}")
    lines.append(f"  状态  : {status}")
    return "\n".join(lines)


class MotorTempWatcher(Node):
    def __init__(self, topics: list[str]):
        super().__init__("go2_motor_temp_watcher")
        self.latest_msg: LowState | None = None
        self.latest_topic = ""
        self.latest_at = 0.0
        for topic in topics:
            self.create_subscription(
                LowState,
                topic,
                lambda msg, t=topic: self._on_state(msg, t),
                qos_profile_sensor_data,
            )

    def _on_state(self, msg: LowState, topic: str) -> None:
        self.latest_msg = msg
        self.latest_topic = topic
        self.latest_at = time.monotonic()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--topic",
        default="",
        help="指定订阅话题（默认同时监听 /lowstate 与 /lf/lowstate）",
    )
    parser.add_argument("--interval", type=float, default=1.0, help="刷新间隔（秒，默认 1.0）")
    parser.add_argument("--timeout", type=float, default=8.0, help="首次等待消息超时（秒，默认 8.0）")
    parser.add_argument("--warn-c", type=int, default=55, help="偏高提示阈值（°C，默认 55）")
    parser.add_argument("--danger-c", type=int, default=65, help="高温预警阈值（°C，默认 65）")
    parser.add_argument("--once", action="store_true", help="打印一次当前温度后立即退出")
    parser.add_argument("--keep-dds-uri", action="store_true", help="保留当前终端 CYCLONEDDS_URI（有线直连时使用）")
    args = parser.parse_args()

    # 无线环境下默认自动加载 cyclonedds_wireless.xml，免去手动 export
    wireless_xml = Path(__file__).resolve().parent / "config" / "cyclonedds_wireless.xml"
    if not args.keep_dds_uri and wireless_xml.is_file():
        os.environ["CYCLONEDDS_URI"] = f"file://{wireless_xml}"

    topics = [args.topic] if args.topic else ["/lf/lowstate", "/lowstate"]
    rclpy.init()
    node = MotorTempWatcher(topics)
    started = time.monotonic()
    last_print = 0.0
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            now = time.monotonic()
            if node.latest_msg is None:
                if now - started >= args.timeout:
                    print(
                        f"等待 {args.timeout:.1f}s 未收到 {topics} 消息，请确认 Go2 已开机且无线/DDS 环境已 source。",
                        file=sys.stderr,
                        flush=True,
                    )
                    return 2
                continue
            if now - last_print >= max(0.2, args.interval) or last_print == 0.0:
                print(
                    format_temp_report(node.latest_msg, node.latest_topic, args.warn_c, args.danger_c),
                    flush=True,
                )
                print("", flush=True)
                last_print = now
                if args.once:
                    return 0
    except KeyboardInterrupt:
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

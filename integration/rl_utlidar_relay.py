#!/usr/bin/env python3
"""Read-only dual-domain relay for /utlidar/cloud in RL mode.

Why this exists:
  In RL mode, the board's `go2_rl_ctrl` feeds `rt/lowcmd` at 500 Hz over `eth0`
  to the Go2 mainboard (192.168.123.161). Launching Nav2's 12 ROS 2 nodes in
  Domain 0 causes `spdp_discovery_relay.py` to flood 192.168.123.161 with SPDP
  discovery packets, stalling `rt/lowcmd` for 0.5-1.7 s and causing a violent
  rear-collapse / catapult.

Architecture:
  - rx worker (ROS_DOMAIN_ID=0, cyclonedds_wireless.xml): the ONLY laptop ROS 2
    node visible to the Go2 mainboard. Subscribes read-only to /utlidar/cloud
    with `raw=True` (zero-copy CDR bytes) and sends length-prefixed frames over
    127.0.0.1 TCP.
  - tx worker (ROS_DOMAIN_ID=10, cyclonedds_local_lo.xml): receives frames from
    127.0.0.1 TCP and republishes the exact raw CDR bytes on /utlidar/cloud to
    local-only localization / Nav2 / RViz nodes.
  - Zero motion topics, zero commands, zero board writes.
"""

from __future__ import annotations

import argparse
import os
from pathlib import Path
import signal
import socket
import struct
import subprocess
import sys
import time

INTEGRATION_DIR = Path(__file__).resolve().parent
DEFAULT_WIRELESS_DDS = INTEGRATION_DIR / "config" / "cyclonedds_wireless.xml"
DEFAULT_LOCAL_DDS = INTEGRATION_DIR / "config" / "cyclonedds_local_lo.xml"
DEFAULT_TOPIC = "/utlidar/cloud"
LOWSTATE_TOPIC = "/lf/lowstate"
KIND_CLOUD = 1
KIND_LOWSTATE = 2
HDR_STRUCT = struct.Struct("!BI")


def _recv_exact(conn: socket.socket, n: int) -> bytes | None:
    buf = bytearray()
    while len(buf) < n:
        chunk = conn.recv(n - len(buf))
        if not chunk:
            return None
        buf.extend(chunk)
    return bytes(buf)


def run_rx(topic: str, host: str, port: int) -> int:
    """Domain 0 worker: read-only /utlidar/cloud + /lf/lowstate -> TCP loopback."""
    import rclpy
    from rclpy.qos import (
        DurabilityPolicy,
        HistoryPolicy,
        QoSProfile,
        ReliabilityPolicy,
        qos_profile_sensor_data,
    )
    from sensor_msgs.msg import PointCloud2
    from unitree_go.msg import LowState

    qos = QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
    )

    state: dict[str, object] = {
        "sock": None,
        "cloud_frames": 0,
        "lowstate_frames": 0,
        "last_log": time.monotonic(),
    }

    def ensure_conn() -> socket.socket | None:
        s = state["sock"]
        if isinstance(s, socket.socket):
            return s
        try:
            ns = socket.create_connection((host, port), timeout=0.5)
            ns.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            state["sock"] = ns
            return ns
        except OSError:
            return None

    def send_frame(kind: int, raw_msg: bytes) -> None:
        s = ensure_conn()
        if s is None:
            return
        try:
            s.sendall(HDR_STRUCT.pack(kind, len(raw_msg)))
            s.sendall(raw_msg)
            key = "cloud_frames" if kind == KIND_CLOUD else "lowstate_frames"
            state[key] = int(state[key]) + 1
            now = time.monotonic()
            if now - float(state["last_log"]) >= 5.0:
                print(
                    f"[UTLIDAR-RELAY RX] domain={os.environ.get('ROS_DOMAIN_ID')} "
                    f"cloud={state['cloud_frames']} lowstate={state['lowstate_frames']}",
                    flush=True,
                )
                state["last_log"] = now
        except OSError:
            try:
                s.close()
            except OSError:
                pass
            state["sock"] = None

    rclpy.init()
    node = rclpy.create_node("go2_rl_utlidar_relay_rx")
    node.create_subscription(PointCloud2, topic, lambda m: send_frame(KIND_CLOUD, m), qos, raw=True)
    node.create_subscription(
        LowState, LOWSTATE_TOPIC, lambda m: send_frame(KIND_LOWSTATE, m), qos_profile_sensor_data, raw=True
    )
    print(
        f"[UTLIDAR-RELAY RX] listening domain={os.environ.get('ROS_DOMAIN_ID')} "
        f"topics=({topic}, {LOWSTATE_TOPIC}) -> tcp://{host}:{port}",
        flush=True,
    )
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        s = state["sock"]
        if isinstance(s, socket.socket):
            try:
                s.close()
            except OSError:
                pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


def run_tx(topic: str, host: str, port: int) -> int:
    """Domain 10 (lo) worker: TCP loopback -> raw /utlidar/cloud + /lf/lowstate publishers."""
    import rclpy
    from rclpy.qos import (
        DurabilityPolicy,
        HistoryPolicy,
        QoSProfile,
        ReliabilityPolicy,
        qos_profile_sensor_data,
    )
    from sensor_msgs.msg import PointCloud2
    from unitree_go.msg import LowState

    qos = QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
    )

    rclpy.init()
    node = rclpy.create_node("go2_rl_utlidar_relay_tx")
    pub_cloud = node.create_publisher(PointCloud2, topic, qos)
    pub_lowstate = node.create_publisher(LowState, LOWSTATE_TOPIC, qos_profile_sensor_data)

    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((host, port))
    srv.listen(2)
    srv.settimeout(0.5)
    print(
        f"[UTLIDAR-RELAY TX] publishing domain={os.environ.get('ROS_DOMAIN_ID')} "
        f"topics=({topic}, {LOWSTATE_TOPIC}) <- tcp://{host}:{port} (lo only)",
        flush=True,
    )

    stop = False

    def _sig(*_args) -> None:
        nonlocal stop
        stop = True

    signal.signal(signal.SIGINT, _sig)
    signal.signal(signal.SIGTERM, _sig)

    cloud_frames = 0
    lowstate_frames = 0
    last_log = time.monotonic()
    try:
        while not stop and rclpy.ok():
            try:
                conn, _addr = srv.accept()
            except socket.timeout:
                continue
            conn.settimeout(1.0)
            try:
                while not stop and rclpy.ok():
                    hdr = _recv_exact(conn, HDR_STRUCT.size)
                    if hdr is None:
                        break
                    kind, size = HDR_STRUCT.unpack(hdr)
                    if size <= 0 or size > 16 * 1024 * 1024:
                        break
                    payload = _recv_exact(conn, size)
                    if payload is None:
                        break
                    if kind == KIND_CLOUD:
                        pub_cloud.publish(payload)
                        cloud_frames += 1
                    elif kind == KIND_LOWSTATE:
                        pub_lowstate.publish(payload)
                        lowstate_frames += 1
                    now = time.monotonic()
                    if now - last_log >= 5.0:
                        print(
                            f"[UTLIDAR-RELAY TX] domain={os.environ.get('ROS_DOMAIN_ID')} "
                            f"cloud={cloud_frames} lowstate={lowstate_frames}",
                            flush=True,
                        )
                        last_log = now
            except socket.timeout:
                continue
            except OSError:
                pass
            finally:
                try:
                    conn.close()
                except OSError:
                    pass
    finally:
        srv.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


def run_supervisor(args: argparse.Namespace) -> int:
    """Spawn TX (local lo domain) and RX (wireless domain 0) workers cleanly."""
    script = str(Path(__file__).resolve())
    common = [
        sys.executable,
        script,
        "--topic",
        args.topic,
        "--host",
        args.host,
        "--port",
        str(args.port),
    ]

    tx_env = dict(os.environ)
    tx_env["ROS_DOMAIN_ID"] = str(args.local_domain)
    tx_env["CYCLONEDDS_URI"] = f"file://{Path(args.local_dds).resolve()}"
    tx_env["RMW_IMPLEMENTATION"] = "rmw_cyclonedds_cpp"

    rx_env = dict(os.environ)
    rx_env["ROS_DOMAIN_ID"] = str(args.source_domain)
    rx_env["CYCLONEDDS_URI"] = f"file://{Path(args.source_dds).resolve()}"
    rx_env["RMW_IMPLEMENTATION"] = "rmw_cyclonedds_cpp"

    tx_proc = subprocess.Popen(common + ["--role", "tx"], env=tx_env)
    time.sleep(0.4)
    rx_proc = subprocess.Popen(common + ["--role", "rx"], env=rx_env)

    stop = False

    def _handle(_sig, _frame) -> None:
        nonlocal stop
        stop = True

    signal.signal(signal.SIGINT, _handle)
    signal.signal(signal.SIGTERM, _handle)

    print(
        f"[UTLIDAR-RELAY] READY: {args.topic} Domain {args.source_domain} (wireless) "
        f"-> tcp://{args.host}:{args.port} -> Domain {args.local_domain} (lo only)",
        flush=True,
    )
    try:
        while not stop:
            if tx_proc.poll() is not None or rx_proc.poll() is not None:
                break
            time.sleep(0.25)
    finally:
        for p in (rx_proc, tx_proc):
            if p.poll() is None:
                p.terminate()
        for p in (rx_proc, tx_proc):
            try:
                p.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                p.kill()
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--role", choices=("both", "rx", "tx"), default="both")
    parser.add_argument("--topic", default=DEFAULT_TOPIC)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=19015)
    parser.add_argument("--source-domain", type=int, default=0)
    parser.add_argument("--local-domain", type=int, default=10)
    parser.add_argument("--source-dds", default=str(DEFAULT_WIRELESS_DDS))
    parser.add_argument("--local-dds", default=str(DEFAULT_LOCAL_DDS))
    args = parser.parse_args()

    if args.role == "rx":
        return run_rx(args.topic, args.host, args.port)
    if args.role == "tx":
        return run_tx(args.topic, args.host, args.port)
    return run_supervisor(args)


if __name__ == "__main__":
    raise SystemExit(main())

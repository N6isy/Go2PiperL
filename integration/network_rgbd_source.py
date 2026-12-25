"""Receive strictly paired, color-aligned RGB-D frames from the Go2 Orin."""

from __future__ import annotations

import socket
import os
import struct
import time
from dataclasses import dataclass

import numpy as np

from camera_intrinsics import CameraIntrinsics


MAGIC = b"G2RD"
PROTOCOL_VERSION = 1
COLOR_BGR8 = 1
COLOR_JPEG = 2
DEPTH_Z16 = 1
HEADER = struct.Struct("!4sHHIHHHHdf4fII")


@dataclass(frozen=True, slots=True)
class NetworkRgbdFrame:
    color_bgr: np.ndarray
    aligned_depth_m: np.ndarray
    intrinsics: CameraIntrinsics
    timestamp_ms: float
    frame_id: int


class TcpRgbdSource:
    """Read aligned RGB-D and intrinsics from one framed TCP connection."""

    def __init__(
        self,
        *,
        host: str = "192.168.123.18",
        port: int = 5601,
        timeout_s: float = 5.0,
        allow_relay: bool = True,
        retain_packet: bool = False,
    ) -> None:
        if not host.strip():
            raise ValueError("host must not be empty")
        if not 1 <= port <= 65535:
            raise ValueError("port must be between 1 and 65535")
        if timeout_s <= 0.0:
            raise ValueError("timeout must be positive")
        # Internal supervisor wiring only. The dashboard is the sole board
        # consumer; task readers subscribe to its lossless local fan-out.
        relay = os.environ.get("GO2_TASK_RGBD_RELAY", "") if allow_relay else ""
        if relay and host in ("192.168.123.18", "192.168.123.117") and port == 5601:
            host, port_text = relay.rsplit(":", 1)
            port = int(port_text)
        self.host = host
        self.port = port
        self.retain_packet = retain_packet
        self.last_packet = None
        self.timeout_s = timeout_s
        self.device_name = f"Go2 aligned RGB-D {host}:{port}"
        self.serial_number = "reported-by-orin-not-required"
        self._socket: socket.socket | None = None

    @property
    def has_aligned_depth(self) -> bool:
        return True

    def start(self) -> None:
        if self._socket is not None:
            return
        connection = socket.create_connection(
            (self.host, self.port), timeout=self.timeout_s
        )
        connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        connection.settimeout(self.timeout_s)
        self._socket = connection

    def _recv_exactly(self, size: int, stage: str = "payload", *, deadline=None) -> bytes:
        if self._socket is None:
            raise RuntimeError("network RGB-D source is not started")
        output = bytearray(size)
        view = memoryview(output)
        received = 0
        while received < size:
            if deadline is not None:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise ConnectionError(
                        f"RGB-D {self.host}:{self.port} whole-frame deadline exceeded "
                        f"during {stage}: received {received}/{size} bytes")
                self._socket.settimeout(remaining)
            try:
                count = self._socket.recv_into(view[received:])
            except OSError as error:
                raise ConnectionError(
                    f"RGB-D {self.host}:{self.port} {stage} receive failed "
                    f"after {received}/{size} bytes: {error}") from error
            if count == 0:
                raise ConnectionError(
                    f"RGB-D peer {self.host}:{self.port} closed stream "
                    f"during {stage}: received {received}/{size} bytes")
            received += count
        return bytes(output)

    def read(self) -> NetworkRgbdFrame:
        # A trickling TCP peer can satisfy every recv timeout while one frame
        # takes many seconds. Bound the WHOLE paired frame, not each chunk.
        deadline = time.monotonic() + self.timeout_s
        header_payload = self._recv_exactly(HEADER.size, "header", deadline=deadline)
        values = HEADER.unpack(header_payload)
        (
            magic,
            version,
            header_bytes,
            frame_id,
            width,
            height,
            color_format,
            depth_format,
            timestamp_ms,
            depth_scale,
            fx,
            fy,
            cx,
            cy,
            color_bytes,
            depth_bytes,
        ) = values
        if magic != MAGIC:
            raise ValueError(f"bad RGB-D stream magic: {magic!r}")
        if version != PROTOCOL_VERSION or header_bytes != HEADER.size:
            raise ValueError(
                f"unsupported RGB-D protocol version/header: {version}/{header_bytes}"
            )
        if color_format not in (COLOR_BGR8, COLOR_JPEG) or depth_format != DEPTH_Z16:
            raise ValueError(
                f"unsupported RGB-D formats: color={color_format}, depth={depth_format}"
            )
        if not (1 <= width <= 4096 and 1 <= height <= 2160):
            raise ValueError(f"invalid RGB-D dimensions: {width}x{height}")
        expected_color = width * height * 3
        expected_depth = width * height * 2
        color_size_ok = (color_bytes == expected_color if color_format == COLOR_BGR8
                         else 0 < color_bytes <= expected_color + 65536)
        if not color_size_ok or depth_bytes != expected_depth:
            raise ValueError(
                "RGB-D payload size mismatch: "
                f"color={color_bytes}/{expected_color}, depth={depth_bytes}/{expected_depth}"
            )
        if not (0.0 < depth_scale < 0.1):
            raise ValueError(f"invalid depth scale: {depth_scale}")

        color_payload = self._recv_exactly(color_bytes, "color", deadline=deadline)
        depth_payload = self._recv_exactly(depth_bytes, "depth", deadline=deadline)
        if self.retain_packet:
            self.last_packet = header_payload + color_payload + depth_payload
        if color_format == COLOR_JPEG:
            import cv2
            color = cv2.imdecode(np.frombuffer(color_payload, dtype=np.uint8), cv2.IMREAD_COLOR)
            if color is None or color.shape != (height, width, 3):
                raise ValueError("invalid JPEG or decoded dimensions differ from RGB-D header")
        else:
            color = np.frombuffer(color_payload, dtype=np.uint8).reshape(
                height, width, 3
            ).copy()
        # D435i and both current hosts are little-endian. The protocol states
        # Z16 payload endianness explicitly while keeping its header portable.
        depth_raw = np.frombuffer(depth_payload, dtype="<u2").reshape(height, width)
        depth_m = depth_raw.astype(np.float32) * float(depth_scale)
        intrinsics = CameraIntrinsics(
            fx=float(fx),
            fy=float(fy),
            cx=float(cx),
            cy=float(cy),
            width=int(width),
            height=int(height),
        )
        return NetworkRgbdFrame(
            color_bgr=color,
            aligned_depth_m=depth_m,
            intrinsics=intrinsics,
            timestamp_ms=float(timestamp_ms),
            frame_id=int(frame_id),
        )

    def stop(self) -> None:
        connection, self._socket = self._socket, None
        if connection is None:
            return
        try:
            connection.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        connection.close()

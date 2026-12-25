"""Receive the Go2-mounted RGB camera stream over RTP/JPEG."""

from __future__ import annotations

import shutil
import select
import subprocess
import time
from dataclasses import dataclass

import numpy as np

from vision.perception_runtime.models import CameraIntrinsics


@dataclass(frozen=True, slots=True)
class NetworkRgbFrame:
    """Frame compatible with the integration viewer, with no fabricated depth."""

    color_bgr: np.ndarray
    aligned_depth_m: np.ndarray
    intrinsics: CameraIntrinsics
    timestamp_ms: float


class RtpJpegSource:
    """Decode a fixed-size RTP/JPEG stream with the system GStreamer tools."""

    def __init__(
        self,
        *,
        port: int = 5600,
        width: int = 640,
        height: int = 480,
        fx: float = 615.0,
        fy: float | None = None,
        frame_timeout_s: float = 3.0,
    ) -> None:
        if not 1 <= port <= 65535:
            raise ValueError("port must be between 1 and 65535")
        if width <= 0 or height <= 0 or fx <= 0.0 or frame_timeout_s <= 0.0:
            raise ValueError("dimensions, focal length and timeout must be positive")
        self.port = port
        self.width = width
        self.height = height
        self.fx = fx
        self.fy = fx if fy is None else fy
        self.frame_timeout_s = frame_timeout_s
        self.device_name = f"Go2 RTP/JPEG RGB :{port}"
        self.serial_number = "remote-not-forwarded"
        self._process: subprocess.Popen[bytes] | None = None
        self._frame_bytes = width * height * 3

    @property
    def has_aligned_depth(self) -> bool:
        return False

    def start(self) -> None:
        if self._process is not None:
            return
        executable = shutil.which("gst-launch-1.0")
        if executable is None:
            raise RuntimeError("gst-launch-1.0 is required for network RGB input")
        caps = (
            "application/x-rtp,media=video,encoding-name=JPEG,"
            "payload=26,clock-rate=90000"
        )
        raw_caps = (
            f"video/x-raw,format=BGR,width={self.width},height={self.height}"
        )
        command = [
            executable,
            "-q",
            "udpsrc",
            f"port={self.port}",
            f"caps={caps}",
            "!",
            "rtpjpegdepay",
            "!",
            "jpegdec",
            "!",
            "videoconvert",
            "!",
            "videoscale",
            "!",
            raw_caps,
            "!",
            "fdsink",
            "fd=1",
            "sync=false",
        ]
        self._process = subprocess.Popen(
            command,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            bufsize=0,
        )

    def _read_exactly(self, size: int) -> bytes:
        if self._process is None or self._process.stdout is None:
            raise RuntimeError("network RGB source is not started")
        chunks: list[bytes] = []
        remaining = size
        deadline = time.monotonic() + self.frame_timeout_s
        while remaining:
            wait_s = deadline - time.monotonic()
            if wait_s <= 0.0:
                raise TimeoutError(
                    f"no complete network RGB frame within {self.frame_timeout_s:.1f}s"
                )
            readable, _, _ = select.select(
                [self._process.stdout], [], [], wait_s
            )
            if not readable:
                raise TimeoutError(
                    f"no complete network RGB frame within {self.frame_timeout_s:.1f}s"
                )
            chunk = self._process.stdout.read(remaining)
            if chunk:
                chunks.append(chunk)
                remaining -= len(chunk)
                continue
            return_code = self._process.poll()
            detail = ""
            if self._process.stderr is not None:
                detail = self._process.stderr.read().decode("utf-8", errors="replace").strip()
            raise RuntimeError(
                f"network RGB decoder stopped (exit={return_code}): {detail or 'no details'}"
            )
        return b"".join(chunks)

    def read(self) -> NetworkRgbFrame:
        payload = self._read_exactly(self._frame_bytes)
        color = np.frombuffer(payload, dtype=np.uint8).reshape(
            self.height, self.width, 3
        ).copy()
        intrinsics = CameraIntrinsics(
            fx=self.fx,
            fy=self.fy,
            cx=(self.width - 1) / 2.0,
            cy=(self.height - 1) / 2.0,
            width=self.width,
            height=self.height,
        )
        return NetworkRgbFrame(
            color_bgr=color,
            aligned_depth_m=np.zeros((self.height, self.width), dtype=np.float32),
            intrinsics=intrinsics,
            timestamp_ms=time.monotonic() * 1000.0,
        )

    def stop(self) -> None:
        process, self._process = self._process, None
        if process is None:
            return
        process.terminate()
        try:
            process.wait(timeout=2.0)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=1.0)

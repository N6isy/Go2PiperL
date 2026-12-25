from __future__ import annotations

import struct
import unittest
import socket
import threading
import time

import numpy as np

from integration.network_rgbd_source import (
    COLOR_BGR8,
    COLOR_JPEG,
    DEPTH_Z16,
    HEADER,
    MAGIC,
    PROTOCOL_VERSION,
    TcpRgbdSource,
)


class FakeSocket:
    def __init__(self, payload: bytes, chunk_size: int = 5) -> None:
        self.payload = bytearray(payload)
        self.chunk_size = chunk_size

    def recv_into(self, target) -> int:
        if not self.payload:
            return 0
        count = min(len(target), len(self.payload), self.chunk_size)
        target[:count] = self.payload[:count]
        del self.payload[:count]
        return count

    def settimeout(self, timeout) -> None:
        self.timeout = timeout


class NetworkRgbdSourceTests(unittest.TestCase):
    def test_jpeg_color_preserves_depth_pair_and_packet(self):
        import cv2
        color = np.full((16, 24, 3), (20, 180, 230), dtype=np.uint8)
        ok, encoded = cv2.imencode('.jpg', color, [cv2.IMWRITE_JPEG_QUALITY, 90])
        self.assertTrue(ok)
        depth = np.arange(16*24, dtype='<u2').reshape(16, 24)
        packet = HEADER.pack(MAGIC, PROTOCOL_VERSION, HEADER.size, 7, 24, 16,
            COLOR_JPEG, DEPTH_Z16, 55., .001, 100., 100., 12., 8.,
            encoded.size, depth.nbytes) + encoded.tobytes() + depth.tobytes()
        source = TcpRgbdSource(retain_packet=True)
        source._socket = FakeSocket(packet)
        frame = source.read()
        np.testing.assert_array_equal(frame.color_bgr, cv2.imdecode(encoded, cv2.IMREAD_COLOR))
        np.testing.assert_allclose(frame.aligned_depth_m, depth.astype(np.float32)*.001)
        self.assertEqual(source.last_packet, packet)
        self.assertEqual(frame.frame_id, 7)

    def test_corrupt_jpeg_is_rejected(self):
        packet = HEADER.pack(MAGIC, PROTOCOL_VERSION, HEADER.size, 1, 2, 1,
            COLOR_JPEG, DEPTH_Z16, 0., .001, 100., 100., 1., 1., 3, 4) + b'bad' + b'\0'*4
        source = TcpRgbdSource()
        source._socket = FakeSocket(packet)
        with self.assertRaisesRegex(ValueError, 'invalid JPEG'):
            source.read()

    def test_trickling_peer_cannot_extend_whole_frame_timeout(self):
        receiver, sender = socket.socketpair()
        source = TcpRgbdSource(timeout_s=.25)
        source._socket = receiver
        def trickle():
            try:
                for byte in b'G2RD' * 20:
                    sender.sendall(bytes([byte]))
                    time.sleep(.06)
            except OSError:
                pass
            finally:
                sender.close()
        worker = threading.Thread(target=trickle)
        worker.start()
        started = time.monotonic()
        try:
            with self.assertRaises(ConnectionError):
                source.read()
            self.assertLess(time.monotonic()-started, .6)
        finally:
            source.stop()
            worker.join(timeout=1)

    def test_closed_local_relay_is_not_mislabeled_as_orin(self) -> None:
        source = TcpRgbdSource(host="127.0.0.1", port=5606)
        source._socket = FakeSocket(b"")
        with self.assertRaisesRegex(ConnectionError, "127.0.0.1:5606.*header"):
            source.read()

    def test_decodes_partial_tcp_reads_and_depth_scale(self) -> None:
        width, height = 2, 1
        color = bytes((1, 2, 3, 4, 5, 6))
        depth = struct.pack("<HH", 1000, 2000)
        header = HEADER.pack(
            MAGIC,
            PROTOCOL_VERSION,
            HEADER.size,
            42,
            width,
            height,
            COLOR_BGR8,
            DEPTH_Z16,
            123.5,
            0.001,
            100.0,
            101.0,
            0.5,
            0.25,
            len(color),
            len(depth),
        )
        source = TcpRgbdSource()
        source._socket = FakeSocket(header + color + depth)  # type: ignore[assignment]

        frame = source.read()

        self.assertEqual(frame.frame_id, 42)
        self.assertEqual(frame.color_bgr.shape, (1, 2, 3))
        np.testing.assert_allclose(frame.aligned_depth_m, [[1.0, 2.0]])
        self.assertAlmostEqual(frame.intrinsics.fx, 100.0)
        self.assertAlmostEqual(frame.timestamp_ms, 123.5)

    def test_rejects_payload_size_mismatch_before_allocation(self) -> None:
        header = HEADER.pack(
            MAGIC,
            PROTOCOL_VERSION,
            HEADER.size,
            1,
            640,
            480,
            COLOR_BGR8,
            DEPTH_Z16,
            0.0,
            0.001,
            615.0,
            615.0,
            319.5,
            239.5,
            1,
            1,
        )
        source = TcpRgbdSource()
        source._socket = FakeSocket(header)  # type: ignore[assignment]
        with self.assertRaisesRegex(ValueError, "payload size mismatch"):
            source.read()


if __name__ == "__main__":
    unittest.main()

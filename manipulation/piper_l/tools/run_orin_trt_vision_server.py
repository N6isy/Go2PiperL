#!/usr/bin/env python3
"""On-board Jetson Orin NX native TensorRT 8.5 GPU inference server.

Runs directly on the Orin NX host (Python 3.8 + JetPack CUDA 11.4 libcudart +
TensorRT 8.5.2 + OpenCV + NumPy) with ZERO dependency on any remote laptop or
third-party pycuda package. Listens on 127.0.0.1:18870 so the host-networked
PiPER-L container accesses local GPU acceleration over loopback with automatic
CPU fallback if unavailable.
"""
from __future__ import annotations

import argparse
import base64
import ctypes
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import threading
import time
import zlib

import cv2
import numpy as np
import tensorrt as trt


CUDA_MEMCPY_HOST_TO_DEVICE = 1
CUDA_MEMCPY_DEVICE_TO_HOST = 2


class CudaRT:
    """Minimal ctypes wrapper around JetPack libcudart.so (no pycuda needed)."""

    def __init__(self):
        lib = None
        for candidate in (
            "/usr/local/cuda-11.4/lib64/libcudart.so",
            "/usr/local/cuda/lib64/libcudart.so",
            "libcudart.so",
        ):
            try:
                lib = ctypes.CDLL(candidate)
                break
            except OSError:
                continue
        if lib is None:
            raise RuntimeError("libcudart.so not found on Orin NX")
        self.lib = lib
        self.lib.cudaSetDevice.argtypes = [ctypes.c_int]
        self.lib.cudaSetDevice.restype = ctypes.c_int
        self.lib.cudaMalloc.argtypes = [ctypes.POINTER(ctypes.c_void_p), ctypes.c_size_t]
        self.lib.cudaMalloc.restype = ctypes.c_int
        self.lib.cudaFree.argtypes = [ctypes.c_void_p]
        self.lib.cudaFree.restype = ctypes.c_int
        self.lib.cudaStreamCreate.argtypes = [ctypes.POINTER(ctypes.c_void_p)]
        self.lib.cudaStreamCreate.restype = ctypes.c_int
        self.lib.cudaStreamDestroy.argtypes = [ctypes.c_void_p]
        self.lib.cudaStreamDestroy.restype = ctypes.c_int
        self.lib.cudaStreamSynchronize.argtypes = [ctypes.c_void_p]
        self.lib.cudaStreamSynchronize.restype = ctypes.c_int
        self.lib.cudaMemcpyAsync.argtypes = [
            ctypes.c_void_p,
            ctypes.c_void_p,
            ctypes.c_size_t,
            ctypes.c_int,
            ctypes.c_void_p,
        ]
        self.lib.cudaMemcpyAsync.restype = ctypes.c_int
        self._check(self.lib.cudaSetDevice(0), "cudaSetDevice")

    @staticmethod
    def _check(rc: int, op: str):
        if rc != 0:
            raise RuntimeError(f"CUDA error {rc} during {op}")

    def malloc(self, nbytes: int) -> ctypes.c_void_p:
        ptr = ctypes.c_void_p()
        self._check(self.lib.cudaMalloc(ctypes.byref(ptr), ctypes.c_size_t(nbytes)), "cudaMalloc")
        return ptr

    def free(self, ptr: ctypes.c_void_p):
        if ptr and ptr.value:
            self.lib.cudaFree(ptr)

    def create_stream(self) -> ctypes.c_void_p:
        stream = ctypes.c_void_p()
        self._check(self.lib.cudaStreamCreate(ctypes.byref(stream)), "cudaStreamCreate")
        return stream

    def destroy_stream(self, stream: ctypes.c_void_p):
        if stream and stream.value:
            self.lib.cudaStreamDestroy(stream)

    def memcpy_h2d_async(self, dst: ctypes.c_void_p, arr: np.ndarray, stream: ctypes.c_void_p):
        self._check(
            self.lib.cudaMemcpyAsync(
                dst,
                ctypes.c_void_p(arr.ctypes.data),
                ctypes.c_size_t(arr.nbytes),
                CUDA_MEMCPY_HOST_TO_DEVICE,
                stream,
            ),
            "cudaMemcpyAsync(H2D)",
        )

    def memcpy_d2h_async(self, arr: np.ndarray, src: ctypes.c_void_p, stream: ctypes.c_void_p):
        self._check(
            self.lib.cudaMemcpyAsync(
                ctypes.c_void_p(arr.ctypes.data),
                src,
                ctypes.c_size_t(arr.nbytes),
                CUDA_MEMCPY_DEVICE_TO_HOST,
                stream,
            ),
            "cudaMemcpyAsync(D2H)",
        )

    def sync(self, stream: ctypes.c_void_p):
        self._check(self.lib.cudaStreamSynchronize(stream), "cudaStreamSynchronize")


def letterbox_bgr(img: np.ndarray, imgsz: int):
    """Exact Ultralytics LetterBox(new_shape=(imgsz, imgsz), auto=False)."""
    h, w = img.shape[:2]
    r = min(imgsz / float(h), imgsz / float(w))
    new_w, new_h = int(round(w * r)), int(round(h * r))
    dw = (imgsz - new_w) / 2.0
    dh = (imgsz - new_h) / 2.0
    if (w, h) != (new_w, new_h):
        resized = cv2.resize(img, (new_w, new_h), interpolation=cv2.INTER_LINEAR)
    else:
        resized = img
    top, bottom = int(round(dh - 0.1)), int(round(dh + 0.1))
    left, right = int(round(dw - 0.1)), int(round(dw + 0.1))
    padded = cv2.copyMakeBorder(
        resized, top, bottom, left, right, cv2.BORDER_CONSTANT, value=(114, 114, 114)
    )
    # BGR -> RGB, HWC -> CHW, float32 [0, 1]
    rgb = cv2.cvtColor(padded, cv2.COLOR_BGR2RGB)
    chw = np.ascontiguousarray(rgb.transpose(2, 0, 1), dtype=np.float32) * (1.0 / 255.0)
    return chw[None, ...], r, left, top, new_w, new_h


def _sigmoid(x: np.ndarray) -> np.ndarray:
    return 1.0 / (1.0 + np.exp(-np.clip(x, -40.0, 40.0)))


class TrtSegEngine:
    def __init__(self, cuda: CudaRT, runtime: trt.Runtime, engine_path: Path, meta: dict):
        self.cuda = cuda
        self.meta = meta
        self.imgsz = int(meta["imgsz"])
        self.names = {int(k): str(v) for k, v in meta["names"].items()}
        self.num_classes = len(self.names)
        self.engine = runtime.deserialize_cuda_engine(engine_path.read_bytes())
        if self.engine is None:
            raise RuntimeError(f"Failed to deserialize TRT engine: {engine_path}")
        self.context = self.engine.create_execution_context()
        self.stream = cuda.create_stream()

        self.bindings = [0] * self.engine.num_bindings
        self.dev_ptrs = []
        self.host_in = None
        self.in_idx = None
        self.out_bufs = {}
        for idx in range(self.engine.num_bindings):
            name = self.engine.get_binding_name(idx)
            shape = tuple(self.engine.get_binding_shape(idx))
            dtype = trt.nptype(self.engine.get_binding_dtype(idx))
            host_arr = np.empty(shape, dtype=dtype)
            dev_ptr = cuda.malloc(host_arr.nbytes)
            self.dev_ptrs.append(dev_ptr)
            self.bindings[idx] = int(dev_ptr.value)
            if self.engine.binding_is_input(idx):
                self.in_idx = idx
                self.host_in = host_arr
                self.dev_in = dev_ptr
            else:
                self.out_bufs[name] = (idx, host_arr, dev_ptr)

        # Warmup once on GPU so CUDA kernels and clocks stabilize.
        self.host_in.fill(0)
        self._infer_raw(self.host_in)

    def _infer_raw(self, inp: np.ndarray):
        np.copyto(self.host_in, inp)
        self.cuda.memcpy_h2d_async(self.dev_in, self.host_in, self.stream)
        ok = self.context.execute_async_v2(self.bindings, int(self.stream.value))
        if not ok:
            raise RuntimeError("TensorRT execute_async_v2 failed")
        for _, host_arr, dev_ptr in self.out_bufs.values():
            self.cuda.memcpy_d2h_async(host_arr, dev_ptr, self.stream)
        self.cuda.sync(self.stream)
        return self.out_bufs["output0"][1], self.out_bufs["output1"][1]

    def predict(
        self,
        color_bgr: np.ndarray,
        *,
        conf: float,
        iou: float,
        max_det: int,
        mask_threshold: float,
    ) -> tuple[list[dict], float]:
        t0 = time.monotonic()
        orig_h, orig_w = color_bgr.shape[:2]
        inp, ratio, pad_x, pad_y, new_w, new_h = letterbox_bgr(color_bgr, self.imgsz)
        out0, out1 = self._infer_raw(inp)
        # out0: (1, 4 + nc + 32, N), out1: (1, 32, mh, mw)
        pred = out0[0].astype(np.float32, copy=False).T  # (N, 4 + nc + 32)
        protos = out1[0].astype(np.float32, copy=False)  # (32, mh, mw)
        nc = self.num_classes

        cls_scores = pred[:, 4 : 4 + nc]
        class_ids = np.argmax(cls_scores, axis=1)
        scores = cls_scores[np.arange(pred.shape[0]), class_ids]
        keep = scores >= conf
        if not np.any(keep):
            return [], round((time.monotonic() - t0) * 1000.0, 2)

        pred = pred[keep]
        scores = scores[keep]
        class_ids = class_ids[keep]

        # Convert cx, cy, w, h -> x1, y1, x2, y2 in letterbox coords
        cx, cy, bw, bh = pred[:, 0], pred[:, 1], pred[:, 2], pred[:, 3]
        x1 = cx - bw * 0.5
        y1 = cy - bh * 0.5
        x2 = cx + bw * 0.5
        y2 = cy + bh * 0.5
        mask_coeffs = pred[:, 4 + nc :]

        # Class-aware NMS (matches Ultralytics max_wh=7680 offset)
        offsets = class_ids.astype(np.float32) * 7680.0
        nms_boxes = np.stack([x1 + offsets, y1 + offsets, bw, bh], axis=1).tolist()
        indices = cv2.dnn.NMSBoxes(nms_boxes, scores.tolist(), float(conf), float(iou))
        if len(indices) == 0:
            return [], round((time.monotonic() - t0) * 1000.0, 2)
        sel = np.asarray(indices).reshape(-1)
        # Sort by confidence descending and cap by max_det
        order = np.argsort(-scores[sel])[:max_det]
        sel = sel[order]

        x1, y1, x2, y2 = x1[sel], y1[sel], x2[sel], y2[sel]
        scores = scores[sel]
        class_ids = class_ids[sel]
        mask_coeffs = mask_coeffs[sel]

        # Map boxes back to original image pixels
        ox1 = np.clip((x1 - pad_x) / ratio, 0.0, float(orig_w))
        oy1 = np.clip((y1 - pad_y) / ratio, 0.0, float(orig_h))
        ox2 = np.clip((x2 - pad_x) / ratio, 0.0, float(orig_w))
        oy2 = np.clip((y2 - pad_y) / ratio, 0.0, float(orig_h))

        # Decode prototype masks -> exact native-resolution retina masks
        # Upsample proto to full (imgsz, imgsz) first so letterbox pad_x/pad_y
        # crops on exact integer boundaries without half-stride rounding shift.
        c_dim, mh, mw = protos.shape
        raw_masks = _sigmoid(mask_coeffs @ protos.reshape(c_dim, -1)).reshape(-1, mh, mw)

        detections = []
        for idx in range(len(sel)):
            full_prob = cv2.resize(raw_masks[idx], (self.imgsz, self.imgsz), interpolation=cv2.INTER_LINEAR)
            cropped = full_prob[pad_y : pad_y + new_h, pad_x : pad_x + new_w]
            upsampled = cv2.resize(cropped, (orig_w, orig_h), interpolation=cv2.INTER_LINEAR)
            bx1 = max(0, int(np.floor(ox1[idx])))
            by1 = max(0, int(np.floor(oy1[idx])))
            bx2 = min(orig_w, int(np.ceil(ox2[idx])))
            by2 = min(orig_h, int(np.ceil(oy2[idx])))
            mask_bool = np.zeros((orig_h, orig_w), dtype=np.uint8)
            if bx2 > bx1 and by2 > by1:
                mask_bool[by1:by2, bx1:bx2] = (upsampled[by1:by2, bx1:bx2] >= mask_threshold).astype(np.uint8)
            packed = np.packbits(mask_bool.ravel()).tobytes()
            mask_b64 = base64.b64encode(zlib.compress(packed, level=1)).decode("ascii")
            cid = int(class_ids[idx])
            detections.append(
                dict(
                    instance_id=idx + 1,
                    class_id=cid,
                    class_name=self.names.get(cid, str(cid)),
                    confidence=float(scores[idx]),
                    bbox_xyxy=[
                        max(0, int(round(ox1[idx]))),
                        max(0, int(round(oy1[idx]))),
                        min(orig_w - 1, int(round(ox2[idx]))),
                        min(orig_h - 1, int(round(oy2[idx]))),
                    ],
                    mask_packbits_zlib_b64=mask_b64,
                )
            )
        inference_ms = round((time.monotonic() - t0) * 1000.0, 2)
        return detections, inference_ms


class EngineRegistry:
    def __init__(self, engine_dir: Path):
        self.engine_dir = engine_dir.resolve()
        manifest_path = self.engine_dir / "engines_manifest.json"
        if not manifest_path.is_file():
            raise FileNotFoundError(f"Missing TensorRT manifest: {manifest_path}")
        self.manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        self.cuda = CudaRT()
        self.trt_logger = trt.Logger(trt.Logger.WARNING)
        self.trt_runtime = trt.Runtime(self.trt_logger)
        self._lock = threading.Lock()
        self._engines = {}
        self.models_by_sha = {}
        for key, entry in self.manifest.items():
            engine_path = self.engine_dir / entry["engine_file"]
            if engine_path.is_file():
                self.models_by_sha[entry["model_sha256"]] = entry["target"]

    def preload_all(self):
        with self._lock:
            for key, entry in self.manifest.items():
                engine_path = self.engine_dir / entry["engine_file"]
                if engine_path.is_file() and key not in self._engines:
                    self._engines[key] = TrtSegEngine(self.cuda, self.trt_runtime, engine_path, entry)

    def predict(self, payload: dict) -> dict:
        sha = str(payload["model_sha256"])
        imgsz = int(payload["imgsz"])
        key = f"{sha}:{imgsz}"
        if key not in self.manifest:
            raise KeyError(f"No TensorRT engine registered for {key}")
        png_bytes = base64.b64decode(payload["png_b64"])
        color_bgr = cv2.imdecode(np.frombuffer(png_bytes, dtype=np.uint8), cv2.IMREAD_COLOR)
        if color_bgr is None:
            raise ValueError("Failed to decode PNG image")
        with self._lock:
            eng = self._engines.get(key)
            if eng is None:
                entry = self.manifest[key]
                engine_path = self.engine_dir / entry["engine_file"]
                if not engine_path.is_file():
                    raise FileNotFoundError(f"Engine file missing: {engine_path}")
                eng = TrtSegEngine(self.cuda, self.trt_runtime, engine_path, entry)
                self._engines[key] = eng
            detections, inference_ms = eng.predict(
                color_bgr,
                conf=float(payload["confidence"]),
                iou=float(payload["nms_iou"]),
                max_det=int(payload["maximum_detections"]),
                mask_threshold=float(payload["mask_threshold"]),
            )
        return dict(
            ok=True,
            backend="orin_nx_tensorrt_fp16",
            trt_version=str(trt.__version__),
            cuda=True,
            height=int(color_bgr.shape[0]),
            width=int(color_bgr.shape[1]),
            inference_ms=inference_ms,
            detections=detections,
        )


def make_handler(registry: EngineRegistry):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format, *args):
            return

        def _send_json(self, code: int, body: dict):
            raw = json.dumps(body, ensure_ascii=False).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)

        def do_GET(self):
            if self.path == "/health":
                self._send_json(
                    200,
                    dict(
                        ready=True,
                        cuda=True,
                        backend="orin_nx_tensorrt_fp16",
                        trt_version=str(trt.__version__),
                        models=registry.models_by_sha,
                        loaded_engines=sorted(registry._engines.keys()),
                    ),
                )
                return
            self._send_json(404, dict(ok=False, error="not found"))

        def do_POST(self):
            if self.path != "/predict":
                self._send_json(404, dict(ok=False, error="not found"))
                return
            try:
                length = int(self.headers.get("Content-Length", "0"))
                if length <= 0 or length > 20_000_000:
                    raise ValueError(f"invalid content length: {length}")
                payload = json.loads(self.rfile.read(length).decode("utf-8"))
                result = registry.predict(payload)
                self._send_json(200, result)
            except KeyError as exc:
                self._send_json(400, dict(ok=False, error=str(exc)))
            except Exception as exc:
                self._send_json(500, dict(ok=False, error=repr(exc)))

    return Handler


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=18870)
    parser.add_argument(
        "--engine-dir",
        type=Path,
        default=Path("/home/lzq/Project/piper_l_releases/20261117_01/trt_engines"),
    )
    parser.add_argument("--preload-all", action="store_true")
    args = parser.parse_args()

    registry = EngineRegistry(args.engine_dir)
    if args.preload_all:
        registry.preload_all()

    server = ThreadingHTTPServer((args.host, args.port), make_handler(registry))
    print(
        json.dumps(
            dict(
                ready=True,
                host=args.host,
                port=args.port,
                backend="orin_nx_tensorrt_fp16",
                trt_version=str(trt.__version__),
                models=registry.models_by_sha,
                loaded_engines=sorted(registry._engines.keys()),
            ),
            ensure_ascii=False,
        ),
        flush=True,
    )
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


if __name__ == "__main__":
    main()

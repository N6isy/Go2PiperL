from __future__ import annotations

import base64
import hashlib
import json
import os
from pathlib import Path
import sys
from typing import Any
import urllib.request
import zlib

import cv2
import numpy as np
import torch

from .models import RawDetection


class YoloSegmenter:
    def __init__(self, model_path: str | Path, config: dict[str, Any], cache_dir: str | Path):
        # A launcher or integrator may keep the release directory read-only.
        # Honour its writable cache location before touching the package tree.
        cache_dir = Path(os.environ.get("YOLO_CONFIG_DIR", str(cache_dir))).resolve()
        cache_dir.mkdir(parents=True, exist_ok=True)
        os.environ.setdefault("YOLO_CONFIG_DIR", str(cache_dir))

        self.model_path = Path(model_path).resolve()
        if not self.model_path.is_file():
            raise FileNotFoundError(f"Model not found: {self.model_path}")
        self.model_sha256 = hashlib.sha256(self.model_path.read_bytes()).hexdigest()
        self.config = config
        self.device = self._choose_device(str(config["model"].get("device", "auto")))
        self.remote_url = os.environ.get("PIPER_REMOTE_VISION_URL", "").strip().rstrip("/")
        self._remote_ready = self._probe_remote() if (self.device == "cpu" and self.remote_url) else False
        self._model = None
        if not self._remote_ready:
            self._ensure_local_model()

    def _ensure_local_model(self):
        if self._model is None:
            # Import only after YOLO_CONFIG_DIR is writable.
            from ultralytics import YOLO

            self._model = YOLO(str(self.model_path))
        return self._model

    @property
    def model(self):
        return self._ensure_local_model()

    def _probe_remote(self) -> bool:
        try:
            with urllib.request.urlopen(f"{self.remote_url}/health", timeout=0.35) as resp:
                info = json.loads(resp.read().decode("utf-8"))
            return bool(info.get("ready") and self.model_sha256 in info.get("models", {}))
        except Exception:
            return False

    def _predict_remote(self, color_bgr: np.ndarray) -> list[RawDetection] | None:
        if not self.remote_url:
            return None
        ok, encoded = cv2.imencode(".png", color_bgr, [cv2.IMWRITE_PNG_COMPRESSION, 1])
        if not ok:
            return None
        model_cfg = self.config["model"]
        body = json.dumps(
            dict(
                model_sha256=self.model_sha256,
                imgsz=int(model_cfg["imgsz"]),
                confidence=float(model_cfg["confidence"]),
                nms_iou=float(model_cfg["nms_iou"]),
                maximum_detections=int(model_cfg["maximum_detections"]),
                mask_threshold=float(model_cfg["mask_threshold"]),
                png_b64=base64.b64encode(encoded.tobytes()).decode("ascii"),
            )
        ).encode("utf-8")
        req = urllib.request.Request(
            f"{self.remote_url}/predict",
            data=body,
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        try:
            with urllib.request.urlopen(req, timeout=4.0) as resp:
                data = json.loads(resp.read().decode("utf-8"))
            if not data.get("ok"):
                raise RuntimeError(str(data.get("error", "remote vision failed")))
            height, width = color_bgr.shape[:2]
            total_pixels = height * width
            detections: list[RawDetection] = []
            for item in data.get("detections", []):
                packed = zlib.decompress(base64.b64decode(item["mask_packbits_zlib_b64"]))
                bits = np.unpackbits(np.frombuffer(packed, dtype=np.uint8))[:total_pixels]
                mask_bool = bits.reshape((height, width)).astype(bool)
                x1, y1, x2, y2 = item["bbox_xyxy"]
                detections.append(
                    RawDetection(
                        instance_id=int(item["instance_id"]),
                        class_id=int(item["class_id"]),
                        class_name=str(item["class_name"]),
                        confidence=float(item["confidence"]),
                        mask=mask_bool,
                        bbox_xyxy=(int(x1), int(y1), int(x2), int(y2)),
                    )
                )
            self._remote_ready = True
            return detections
        except Exception as exc:
            self._remote_ready = False
            print(f"[YoloSegmenter] remote GPU fallback to local CPU: {exc!r}", file=sys.stderr, flush=True)
            return None

    @staticmethod
    def _choose_device(requested: str) -> str:
        if requested != "auto":
            return requested
        return "0" if torch.cuda.is_available() else "cpu"

    def predict(self, color_bgr: np.ndarray) -> list[RawDetection]:
        if self.device == "cpu" and self.remote_url:
            if self._remote_ready or self._probe_remote():
                remote_result = self._predict_remote(color_bgr)
                if remote_result is not None:
                    return remote_result
        model_cfg = self.config["model"]
        result = self._ensure_local_model().predict(
            source=color_bgr,
            imgsz=int(model_cfg["imgsz"]),
            conf=float(model_cfg["confidence"]),
            iou=float(model_cfg["nms_iou"]),
            max_det=int(model_cfg["maximum_detections"]),
            device=self.device,
            retina_masks=True,  # Explicit every call: Ultralytics keeps prior call arguments.
            verbose=False,
        )[0]
        if result.boxes is None or result.masks is None:
            return []

        height, width = color_bgr.shape[:2]
        masks = result.masks.data.detach().cpu().numpy()
        classes = result.boxes.cls.detach().cpu().numpy().astype(int)
        confidences = result.boxes.conf.detach().cpu().numpy()
        boxes = result.boxes.xyxy.detach().cpu().numpy()
        names = result.names
        detections: list[RawDetection] = []
        for index, (mask, class_id, confidence, box) in enumerate(
            zip(masks, classes, confidences, boxes), start=1
        ):
            if mask.shape != (height, width):
                mask = cv2.resize(mask, (width, height), interpolation=cv2.INTER_NEAREST)
            mask_bool = mask >= float(model_cfg["mask_threshold"])
            x1, y1, x2, y2 = box
            bbox = (
                max(0, int(round(x1))),
                max(0, int(round(y1))),
                min(width - 1, int(round(x2))),
                min(height - 1, int(round(y2))),
            )
            detections.append(
                RawDetection(
                    instance_id=index,
                    class_id=int(class_id),
                    class_name=str(names[int(class_id)]),
                    confidence=float(confidence),
                    mask=mask_bool,
                    bbox_xyxy=bbox,
                )
            )
        return detections

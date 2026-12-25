"""板端 grasp_6dof 远程 2 帧语义分割客户端（调用开发机 RTX 5070 YOLOE HTTP 服务）。

特点：
- 单次抓取仅在粗观察 1 帧 + 近距静拍 1 帧调用开发机 `/infer_wrist`，彻底免去板端容器导出新 TRT 引擎。
- JPEG 质量 88，超时 2.0s，失败自动重试 1 次。
- 若返回多实例，按 3D 质心距离黄金抓取中心 body=(0.430, 0.0) 或近距 ref_xy_base 最近者择优。
"""
from __future__ import annotations

import base64
import json
import math
import os
from typing import Any
import urllib.error
import urllib.request
import zlib

import cv2
import numpy as np


DEFAULT_DEV_YOLOE_URL = "http://192.168.123.111:18875/infer_wrist"


def decode_remote_mask(det: dict[str, Any], shape_hw: tuple[int, int]) -> np.ndarray:
    """解码服务端返回的掩膜（优先高速 packbits+zlib，兜底 RLE 与 bbox）。"""
    h, w = int(shape_hw[0]), int(shape_hw[1])
    if det.get("mask_packbits_zlib_b64"):
        raw = zlib.decompress(base64.b64decode(det["mask_packbits_zlib_b64"]))
        return np.unpackbits(np.frombuffer(raw, dtype=np.uint8))[: h * w].reshape(h, w).astype(bool)
    rle = det.get("mask_rle")
    if isinstance(rle, dict) and isinstance(rle.get("counts"), list):
        counts = rle["counts"]
        flat = np.zeros(h * w, dtype=bool)
        pos = 0
        val = False
        for cnt in counts:
            c = int(cnt)
            if val and c > 0:
                flat[pos : min(pos + c, h * w)] = True
            pos += c
            val = not val
        return flat.reshape(h, w)
    bbox = det.get("bbox_xyxy") or [0, 0, 0, 0]
    x1, y1, x2, y2 = [int(v) for v in bbox]
    m = np.zeros((h, w), dtype=bool)
    m[max(0, y1) : min(h, y2), max(0, x1) : min(w, x2)] = True
    return m


def _estimate_mask_base_xy(
    mask_bool: np.ndarray,
    depth_m: np.ndarray,
    intrinsics: dict[str, Any],
    base_from_camera: np.ndarray,
) -> tuple[float, float] | None:
    valid = mask_bool & np.isfinite(depth_m) & (depth_m >= 0.16) & (depth_m <= 1.35)
    vs, us = np.nonzero(valid)
    if vs.size < 10:
        return None
    if vs.size > 400:
        idx = np.linspace(0, vs.size - 1, 400, dtype=int)
        vs, us = vs[idx], us[idx]
    z = depth_m[vs, us].astype(np.float64)
    fx = float(intrinsics["fx"])
    fy = float(intrinsics["fy"])
    cx = float(intrinsics["cx"])
    cy = float(intrinsics["cy"])
    pc = np.column_stack(((us.astype(np.float64) - cx) * z / fx, (vs.astype(np.float64) - cy) * z / fy, z))
    t = np.asarray(base_from_camera, dtype=np.float64)
    pb = pc @ t[:3, :3].T + t[:3, 3]
    return float(np.median(pb[:, 0])), float(np.median(pb[:, 1]))


def select_best_wrist_detection(
    detections: list[dict[str, Any]],
    shape_hw: tuple[int, int],
    *,
    ref_xy_base: tuple[float, float] | None = None,
    golden_xy_base: tuple[float, float] = (0.430, 0.0),
    depth_m: np.ndarray | None = None,
    intrinsics: dict[str, Any] | None = None,
    base_from_camera: np.ndarray | None = None,
) -> tuple[np.ndarray, float, dict[str, Any]]:
    """从多个候选中选择最接近目标参考点（近距 ref_xy 或黄金抓取区中心）的实例。"""
    if not detections:
        raise RuntimeError("开发机 YOLOE 腕部服务未检出任何目标")
    h, w = int(shape_hw[0]), int(shape_hw[1])
    target_xy = ref_xy_base if ref_xy_base is not None else golden_xy_base
    cx_img, cy_img = 0.5 * w, 0.5 * h
    diag = math.hypot(w, h)

    best_score = float("inf")
    best_mask: np.ndarray | None = None
    best_conf = 0.0
    best_det: dict[str, Any] = detections[0]

    for det in detections:
        mask = decode_remote_mask(det, (h, w))
        conf = float(det.get("confidence", 0.0))
        if depth_m is not None and intrinsics is not None and base_from_camera is not None:
            xy = _estimate_mask_base_xy(mask, depth_m, intrinsics, base_from_camera)
        else:
            xy = None

        if xy is not None:
            dist = math.hypot(xy[0] - float(target_xy[0]), xy[1] - float(target_xy[1]))
            # 距离越近越好，置信度作为小权重破平局
            rank = dist - 0.05 * conf
        else:
            x1, y1, x2, y2 = det.get("bbox_xyxy") or [0, 0, w, h]
            d_img = math.hypot(0.5 * (float(x1) + float(x2)) - cx_img, 0.5 * (float(y1) + float(y2)) - cy_img)
            rank = (d_img / max(diag, 1.0)) - 0.20 * conf

        if rank < best_score:
            best_score = rank
            best_mask = mask
            best_conf = conf
            best_det = det

    assert best_mask is not None
    return best_mask, best_conf, best_det


def predict_mask_via_dev_yoloe(
    color_bgr: np.ndarray,
    target_prompt: str,
    *,
    server_url: str | None = None,
    timeout_s: float = 2.0,
    retries: int = 1,
    conf: float = 0.25,
    imgsz: int = 640,
    fallback_all_positive: bool = True,
    ref_xy_base: tuple[float, float] | None = None,
    depth_m: np.ndarray | None = None,
    intrinsics: dict[str, Any] | None = None,
    base_from_camera: np.ndarray | None = None,
) -> tuple[np.ndarray, float, dict[str, Any]]:
    """通过局域网 HTTP 调用开发机 RTX 5070 YOLOE `/infer_wrist` 接口。"""
    url = (server_url or os.environ.get("PIPER_DEV_YOLOE_URL") or DEFAULT_DEV_YOLOE_URL).strip()
    if not url.endswith("/infer_wrist"):
        url = url.rstrip("/") + "/infer_wrist"

    ok_enc, jpg_buf = cv2.imencode(".jpg", color_bgr, [cv2.IMWRITE_JPEG_QUALITY, 88])
    if not ok_enc:
        raise RuntimeError("腕部 RGB 图像 JPEG 编码失败")

    payload = json.dumps(
        {
            "image_jpeg_b64": base64.b64encode(jpg_buf.tobytes()).decode("ascii"),
            "target_prompt": str(target_prompt).strip(),
            "fallback_all_positive": bool(fallback_all_positive),
            "imgsz": int(imgsz),
            "conf": float(conf),
        },
        separators=(",", ":"),
    ).encode("utf-8")

    last_err: Exception | None = None
    data: dict[str, Any] | None = None
    for attempt in range(max(1, int(retries) + 1)):
        req = urllib.request.Request(
            url,
            data=payload,
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        try:
            with urllib.request.urlopen(req, timeout=float(timeout_s)) as resp:
                data = json.loads(resp.read().decode("utf-8"))
            break
        except (OSError, urllib.error.URLError, ValueError, TimeoutError) as exc:
            last_err = exc
            if attempt >= int(retries):
                raise RuntimeError(f"开发机 YOLOE 腕部服务请求失败 ({url}): {exc}") from exc

    if not data or not data.get("ok"):
        raise RuntimeError(f"开发机 YOLOE 腕部服务返回异常: {data or last_err}")

    dets = list(data.get("detections") or [])
    if not dets:
        raise RuntimeError(f"开发机 YOLOE 腕部服务未检出目标 prompt={target_prompt!r}")

    h, w = int(color_bgr.shape[0]), int(color_bgr.shape[1])
    mask, best_conf, best_det = select_best_wrist_detection(
        dets,
        (h, w),
        ref_xy_base=ref_xy_base,
        depth_m=depth_m,
        intrinsics=intrinsics,
        base_from_camera=base_from_camera,
    )
    meta = {
        "matched_prompt": data.get("matched_prompt", best_det.get("label", target_prompt)),
        "used_fallback": bool(data.get("used_fallback", False)),
        "server_latency_ms": float(data.get("latency_ms", 0.0)),
        "selected_label": str(best_det.get("label", target_prompt)),
        "candidate_count": len(dets),
    }
    return mask, best_conf, meta

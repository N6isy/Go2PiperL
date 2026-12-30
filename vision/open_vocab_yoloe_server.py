#!/usr/bin/env python3
"""开发机（RTX 5070 / conda isaaclab）常驻开放词汇 YOLOE-11m-seg 统一推理服务。

同时为两条链路提供服务：
  - POST /infer_front : 前视全量 positive_prompts + negative_prompts 推理与负样本竞争抑制
  - POST /infer_wrist : 板端 grasp_6dof 抓取阶段单帧语义锚定分割（仅需 2 帧/次抓取）
  - GET  /health      : 返回模型状态、词表数量与 GPU 显存占用

所有权重与缓存目录显式指向大容量数据盘配置，严禁污染根分区。
"""
from __future__ import annotations

import argparse
import base64
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import threading
import time
from typing import Any
import zlib

import cv2
import numpy as np
import yaml

REPO_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_PROMPTS_YAML = REPO_ROOT / "vision" / "config" / "open_trash_prompts.yaml"


def load_open_trash_config(path: Path = DEFAULT_PROMPTS_YAML) -> dict[str, Any]:
    doc = yaml.safe_load(Path(path).read_text(encoding="utf-8")) or {}
    pos = [str(x).strip() for x in (doc.get("positive_prompts") or []) if str(x).strip()]
    neg = [str(x).strip() for x in (doc.get("negative_prompts") or []) if str(x).strip()]
    if not pos:
        raise ValueError(f"配置文件 {path} 缺少非空 positive_prompts")
    forbidden = {"trash", "garbage", "litter", "object", "thing"}
    bad = [p for p in pos if p.lower() in forbidden]
    if bad:
        raise ValueError(f"positive_prompts 禁止使用抽象词 {bad}，请改为具象实体名词")
    doc["positive_prompts"] = pos
    doc["negative_prompts"] = neg
    model_cfg = dict(doc.get("model") or {})
    if os.environ.get("GO2_YOLOE_WEIGHTS"):
        model_cfg["weights_path"] = os.environ["GO2_YOLOE_WEIGHTS"].strip()
    if os.environ.get("GO2_YOLOE_CACHE_DIR"):
        model_cfg["cache_dir"] = os.environ["GO2_YOLOE_CACHE_DIR"].strip()
    doc["model"] = model_cfg
    return doc


def bbox_iou_xyxy(a: list[float] | tuple[float, ...], b: list[float] | tuple[float, ...]) -> float:
    x1 = max(float(a[0]), float(b[0]))
    y1 = max(float(a[1]), float(b[1]))
    x2 = min(float(a[2]), float(b[2]))
    y2 = min(float(a[3]), float(b[3]))
    inter_w = max(0.0, x2 - x1)
    inter_h = max(0.0, y2 - y1)
    inter = inter_w * inter_h
    if inter <= 0.0:
        return 0.0
    area_a = max(0.0, float(a[2]) - float(a[0])) * max(0.0, float(a[3]) - float(a[1]))
    area_b = max(0.0, float(b[2]) - float(b[0])) * max(0.0, float(b[3]) - float(b[1]))
    denom = area_a + area_b - inter
    return float(inter / denom) if denom > 1e-9 else 0.0


def bbox_containment_in_other(inner: list[float] | tuple[float, ...], outer: list[float] | tuple[float, ...]) -> float:
    """计算 inner 框落入 outer 框内部的比例（intersection / area_inner），用于拦截大黄篮框内一角或已入筐物体的误检。"""
    ix1 = max(float(inner[0]), float(outer[0]))
    iy1 = max(float(inner[1]), float(outer[1]))
    ix2 = min(float(inner[2]), float(outer[2]))
    iy2 = min(float(inner[3]), float(outer[3]))
    inter = max(0.0, ix2 - ix1) * max(0.0, iy2 - iy1)
    if inter <= 0.0:
        return 0.0
    area_inner = max(0.0, float(inner[2]) - float(inner[0])) * max(0.0, float(inner[3]) - float(inner[1]))
    return float(inter / area_inner) if area_inner > 1e-9 else 0.0


def suppress_negative_detections(
    raw_detections: list[dict[str, Any]],
    positive_labels: set[str],
    negative_labels: set[str],
    *,
    iou_threshold: float = 0.45,
    containment_threshold: float = 0.45,
    negative_min_conf: float = 0.28,
) -> tuple[list[dict[str, Any]], list[dict[str, Any]]]:
    """基于正/负样本框竞争抑制（IoU + 框内包含率），剔除拖鞋、电线、狗腿、黄篮及篮内已投物体的重叠误检。

    返回: (kept_positives, suppressed_positives)
    """
    neg_dets = [
        d for d in raw_detections
        if str(d.get("label", "")) in negative_labels
    ]
    pos_dets = [
        d for d in raw_detections
        if str(d.get("label", "")) in positive_labels
    ]
    kept: list[dict[str, Any]] = []
    suppressed: list[dict[str, Any]] = []
    for p in pos_dets:
        p_box = p["bbox_xyxy"]
        p_conf = float(p.get("confidence", 0.0))
        blocked_by = None
        for n in neg_dets:
            n_conf = float(n.get("confidence", 0.0))
            if n_conf < negative_min_conf and n_conf <= p_conf:
                continue
            iou = bbox_iou_xyxy(p_box, n["bbox_xyxy"])
            cont = bbox_containment_in_other(p_box, n["bbox_xyxy"])
            if (iou >= iou_threshold or cont >= containment_threshold) and (n_conf >= p_conf or n_conf >= negative_min_conf):
                blocked_by = (str(n.get("label", "")), round(n_conf, 4), round(iou, 3), round(cont, 3))
                break
        if blocked_by is not None:
            item = dict(p)
            item["suppressed_by"] = {
                "label": blocked_by[0],
                "confidence": blocked_by[1],
                "iou": blocked_by[2],
                "containment": blocked_by[3],
            }
            suppressed.append(item)
        else:
            kept.append(p)
    return kept, suppressed


def encode_mask_packbits_zlib_b64(mask_bool: np.ndarray) -> str:
    """与板端 18870 TRT 100% 同构的高速掩码编码。"""
    packed = np.packbits(np.asarray(mask_bool, dtype=np.uint8).ravel())
    compressed = zlib.compress(packed.tobytes(), level=1)
    return base64.b64encode(compressed).decode("ascii")


def decode_mask_packbits_zlib_b64(b64_str: str, shape_hw: tuple[int, int]) -> np.ndarray:
    h, w = int(shape_hw[0]), int(shape_hw[1])
    raw = zlib.decompress(base64.b64decode(b64_str))
    return np.unpackbits(np.frombuffer(raw, dtype=np.uint8))[: h * w].reshape(h, w).astype(bool)


def encode_mask_rle(mask_bool: np.ndarray) -> dict[str, Any]:
    """轻量未压缩 RLE 编码（行优先），便于跨语言调试与复核。"""
    arr = np.asarray(mask_bool, dtype=np.uint8)
    h, w = int(arr.shape[0]), int(arr.shape[1])
    flat = arr.ravel()
    if flat.size == 0:
        return {"size": [h, w], "counts": []}
    changes = np.nonzero(flat[1:] != flat[:-1])[0] + 1
    starts = np.concatenate(([0], changes))
    ends = np.concatenate((changes, [flat.size]))
    lengths = (ends - starts).tolist()
    if int(flat[0]) == 1:
        lengths = [0] + lengths
    return {"size": [h, w], "counts": lengths}


def encode_mask_polygon(mask_bool: np.ndarray, max_points: int = 48) -> list[list[int]]:
    u8 = (np.asarray(mask_bool) > 0).astype(np.uint8) * 255
    contours, _ = cv2.findContours(u8, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return []
    largest = max(contours, key=cv2.contourArea)
    peri = cv2.arcLength(largest, True)
    approx = cv2.approxPolyDP(largest, max(1.5, 0.01 * peri), True)
    pts = approx.reshape(-1, 2)
    if len(pts) > max_points:
        idx = np.linspace(0, len(pts) - 1, max_points, dtype=int)
        pts = pts[idx]
    return [[int(x), int(y)] for x, y in pts]


def _configure_cache_env(cache_dir: Path) -> None:
    cache_dir = Path(cache_dir).resolve()
    (cache_dir / "ultralytics").mkdir(parents=True, exist_ok=True)
    (cache_dir / "torch").mkdir(parents=True, exist_ok=True)
    (cache_dir / "hf").mkdir(parents=True, exist_ok=True)
    os.environ.setdefault("YOLO_CONFIG_DIR", str(cache_dir / "ultralytics"))
    os.environ.setdefault("TORCH_HOME", str(cache_dir / "torch"))
    os.environ.setdefault("HF_HOME", str(cache_dir / "hf"))
    os.environ.setdefault("XDG_CACHE_HOME", str(cache_dir))


class OpenVocabYoloeEngine:
    """线程安全的单例 YOLOE-11m-seg 开放词汇分割引擎（带文本 embedding 缓存）。"""

    def __init__(self, config_path: Path = DEFAULT_PROMPTS_YAML) -> None:
        self.config_path = Path(config_path).resolve()
        self.config = load_open_trash_config(self.config_path)
        model_cfg = self.config.get("model") or {}
        cache_dir = Path(str(model_cfg.get("cache_dir") or (Path(str(model_cfg["weights_path"])).parent / "cache")))
        _configure_cache_env(cache_dir)

        self.weights_path = Path(str(model_cfg["weights_path"]))
        self.device = str(model_cfg.get("device", "cuda:0"))
        self.half = bool(model_cfg.get("half", True))
        self.front_imgsz = int(model_cfg.get("front_imgsz", 640))
        self.wrist_imgsz = int(model_cfg.get("wrist_imgsz", 640))
        self.positive_prompts: list[str] = list(self.config["positive_prompts"])
        self.negative_prompts: list[str] = list(self.config["negative_prompts"])

        thr = self.config.get("thresholds") or {}
        self.front_conf = float(thr.get("front_conf", 0.30))
        self.wrist_conf = float(thr.get("wrist_conf", 0.25))
        self.neg_suppress_iou = float(thr.get("negative_suppress_iou", 0.45))
        self.neg_suppress_containment = float(thr.get("negative_suppress_containment", 0.45))
        self.neg_min_conf = float(thr.get("negative_min_conf", 0.28))

        self._lock = threading.Lock()
        self._pe_cache: dict[tuple[str, ...], Any] = {}
        self._active_classes: tuple[str, ...] | None = None

        if not self.weights_path.is_file():
            raise FileNotFoundError(
                f"YOLOE 权重不存在: {self.weights_path}；请先下载至大容量数据盘后再启动服务。"
            )

        # 切换到权重目录加载，防止 MobileCLIP 辅助缓存落到根分区或仓库目录
        orig_cwd = os.getcwd()
        try:
            os.chdir(str(self.weights_path.parent))
            from ultralytics import YOLOE

            self.model = YOLOE(str(self.weights_path))
            # 在首次 half=True predict 之前，以 fp32 预计算全量词表与各单目标腕部词表的文本嵌入，
            # 既消除运行时 CLIP 编码延迟，也彻底避免 fp16/fp32 dtype 冲突
            all_names = self._dedup_names(self.positive_prompts + self.negative_prompts)
            self._precompute_pe_locked(all_names)
            for p in self.positive_prompts:
                neg_list = [n for n in self.negative_prompts if n != p]
                self._precompute_pe_locked(self._dedup_names([p] + neg_list))
            self._ensure_classes_locked(all_names)
            dummy = np.zeros((480, 640, 3), dtype=np.uint8)
            self.model.predict(
                dummy,
                imgsz=self.front_imgsz,
                conf=self.front_conf,
                device=self.device,
                half=self.half,
                verbose=False,
            )
        finally:
            os.chdir(orig_cwd)

    @staticmethod
    def _dedup_names(names: list[str]) -> list[str]:
        seen: set[str] = set()
        out: list[str] = []
        for n in names:
            s = str(n).strip()
            if s and s not in seen:
                seen.add(s)
                out.append(s)
        return out

    def _precompute_pe_locked(self, names: list[str]) -> Any:
        key = tuple(names)
        pe = self._pe_cache.get(key)
        if pe is not None:
            return pe
        orig_cwd = os.getcwd()
        try:
            os.chdir(str(self.weights_path.parent))
            # 若底层网络已被 predict(half=True) 转为 fp16，临时在 fp32 下计算文本特征再恢复
            inner = getattr(self.model, "model", None)
            was_half = False
            if inner is not None:
                try:
                    first_param = next(inner.parameters())
                    was_half = str(first_param.dtype) == "torch.float16"
                except StopIteration:
                    was_half = False
            if was_half and inner is not None:
                inner.float()
            try:
                pe = self.model.get_text_pe(list(key))
            finally:
                if was_half and inner is not None:
                    inner.half()
        finally:
            os.chdir(orig_cwd)
        self._pe_cache[key] = pe
        return pe

    def _ensure_classes_locked(self, names: list[str]) -> None:
        key = tuple(names)
        if self._active_classes == key:
            return
        pe = self._precompute_pe_locked(names)
        inner = getattr(self.model, "model", None)
        use_pe = pe
        if inner is not None and hasattr(pe, "to"):
            try:
                first_param = next(inner.parameters())
                use_pe = pe.to(device=first_param.device, dtype=first_param.dtype)
            except StopIteration:
                pass
        self.model.set_classes(list(key), use_pe)
        self._active_classes = key

    def _predict_raw_locked(
        self,
        image_bgr: np.ndarray,
        names: list[str],
        *,
        imgsz: int,
        conf: float,
    ) -> list[dict[str, Any]]:
        self._ensure_classes_locked(names)
        results = self.model.predict(
            image_bgr,
            imgsz=int(imgsz),
            conf=float(conf),
            device=self.device,
            half=self.half,
            verbose=False,
        )
        if not results:
            return []
        res = results[0]
        boxes = res.boxes
        masks = res.masks
        if boxes is None or len(boxes) == 0:
            return []

        h_img, w_img = int(image_bgr.shape[0]), int(image_bgr.shape[1])
        xyxy_arr = boxes.xyxy.detach().cpu().numpy()
        conf_arr = boxes.conf.detach().cpu().numpy()
        cls_arr = boxes.cls.detach().cpu().numpy().astype(int)
        mask_data = masks.data.detach().cpu().numpy() if masks is not None and masks.data is not None else None

        out: list[dict[str, Any]] = []
        for idx in range(len(cls_arr)):
            cls_i = int(cls_arr[idx])
            if not (0 <= cls_i < len(names)):
                continue
            label = names[cls_i]
            x1, y1, x2, y2 = [int(round(float(v))) for v in xyxy_arr[idx]]
            x1 = max(0, min(w_img - 1, x1))
            y1 = max(0, min(h_img - 1, y1))
            x2 = max(x1 + 1, min(w_img, x2))
            y2 = max(y1 + 1, min(h_img, y2))

            if mask_data is not None and idx < len(mask_data):
                m_raw = mask_data[idx]
                if m_raw.shape != (h_img, w_img):
                    m_resized = cv2.resize(m_raw.astype(np.float32), (w_img, h_img), interpolation=cv2.INTER_LINEAR)
                else:
                    m_resized = m_raw
                mask_bool = m_resized >= 0.5
            else:
                mask_bool = np.zeros((h_img, w_img), dtype=bool)
                mask_bool[y1:y2, x1:x2] = True

            out.append(
                {
                    "label": label,
                    "class_name": label,
                    "confidence": float(conf_arr[idx]),
                    "bbox_xyxy": [x1, y1, x2, y2],
                    "mask_bool": mask_bool,
                }
            )
        return out

    @staticmethod
    def _serialize_detections(
        dets: list[dict[str, Any]],
        *,
        include_polygon: bool = True,
        include_rle: bool = True,
    ) -> list[dict[str, Any]]:
        out: list[dict[str, Any]] = []
        for d in dets:
            mask_bool = d["mask_bool"]
            item: dict[str, Any] = {
                "label": str(d["label"]),
                "class_name": str(d["label"]),
                "confidence": round(float(d["confidence"]), 4),
                "bbox_xyxy": [int(v) for v in d["bbox_xyxy"]],
                "mask_pixels": int(mask_bool.sum()),
                "mask_packbits_zlib_b64": encode_mask_packbits_zlib_b64(mask_bool),
            }
            if include_polygon:
                item["mask_polygon"] = encode_mask_polygon(mask_bool)
            if include_rle:
                item["mask_rle"] = encode_mask_rle(mask_bool)
            out.append(item)
        return out

    def infer_front(
        self,
        image_bgr: np.ndarray,
        *,
        imgsz: int | None = None,
        conf: float | None = None,
        include_polygon: bool = False,
        include_rle: bool = False,
    ) -> dict[str, Any]:
        t0 = time.perf_counter()
        use_imgsz = int(imgsz or self.front_imgsz)
        use_conf = float(conf if conf is not None else self.front_conf)
        query_conf = min(use_conf, self.neg_min_conf)
        names = self._dedup_names(self.positive_prompts + self.negative_prompts)
        pos_set = set(self.positive_prompts)
        neg_set = set(self.negative_prompts) - pos_set

        with self._lock:
            raw = self._predict_raw_locked(image_bgr, names, imgsz=use_imgsz, conf=query_conf)

        kept, suppressed = suppress_negative_detections(
            raw,
            pos_set,
            neg_set,
            iou_threshold=self.neg_suppress_iou,
            containment_threshold=self.neg_suppress_containment,
            negative_min_conf=self.neg_min_conf,
        )
        kept = [d for d in kept if float(d["confidence"]) >= use_conf]
        kept.sort(key=lambda d: float(d["confidence"]), reverse=True)
        neg_boxes = [
            {
                "label": str(d["label"]),
                "confidence": round(float(d["confidence"]), 4),
                "bbox_xyxy": [int(v) for v in d["bbox_xyxy"]],
            }
            for d in raw
            if str(d.get("label", "")) in neg_set and float(d.get("confidence", 0.0)) >= self.neg_min_conf
        ]
        latency_ms = round((time.perf_counter() - t0) * 1000.0, 2)
        return {
            "ok": True,
            "latency_ms": latency_ms,
            "suppressed_count": len(suppressed),
            "detections": self._serialize_detections(kept, include_polygon=include_polygon, include_rle=include_rle),
            "negative_boxes": neg_boxes,
        }

    def _unrotate_detections_to_orig(
        self,
        dets: list[dict[str, Any]],
        rot_code: int | None,
        orig_hw: tuple[int, int],
    ) -> list[dict[str, Any]]:
        """将旋转 TTA 检出的掩膜与包围盒精确逆旋转回原图坐标系。"""
        if rot_code is None:
            return dets
        inv_map = {
            cv2.ROTATE_90_CLOCKWISE: cv2.ROTATE_90_COUNTERCLOCKWISE,
            cv2.ROTATE_90_COUNTERCLOCKWISE: cv2.ROTATE_90_CLOCKWISE,
            cv2.ROTATE_180: cv2.ROTATE_180,
        }
        inv_code = inv_map[rot_code]
        h_orig, w_orig = int(orig_hw[0]), int(orig_hw[1])
        out: list[dict[str, Any]] = []
        for d in dets:
            m_u8 = np.asarray(d["mask_bool"], dtype=np.uint8)
            m_back = cv2.rotate(m_u8, inv_code) > 0
            if m_back.shape != (h_orig, w_orig):
                continue
            ys, xs = np.nonzero(m_back)
            if ys.size > 0:
                bbox = [int(xs.min()), int(ys.min()), int(xs.max()) + 1, int(ys.max()) + 1]
            else:
                bbox = list(d["bbox_xyxy"])
            item = dict(d)
            item["mask_bool"] = m_back
            item["bbox_xyxy"] = bbox
            out.append(item)
        return out

    def infer_wrist(
        self,
        image_bgr: np.ndarray,
        *,
        target_prompt: str,
        fallback_all_positive: bool = True,
        imgsz: int | None = None,
        conf: float | None = None,
    ) -> dict[str, Any]:
        t0 = time.perf_counter()
        prompt = str(target_prompt or "").strip()
        use_imgsz = int(imgsz or self.wrist_imgsz)
        use_conf = float(conf if conf is not None else self.wrist_conf)
        query_conf = min(use_conf, self.neg_min_conf)
        h_img, w_img = int(image_bgr.shape[0]), int(image_bgr.shape[1])

        matched_prompt = prompt
        used_fallback = False
        tta_rotation = "none"
        kept: list[dict[str, Any]] = []

        # 仅在原图未检出时启用腕部旋转 TTA，消除 joint6 旋歪近距特写导致的漏检（正常命中 0 额外开销）
        rot_specs: list[tuple[str, int | None]] = [
            ("none", None),
            ("rot90ccw", cv2.ROTATE_90_COUNTERCLOCKWISE),
            ("rot90cw", cv2.ROTATE_90_CLOCKWISE),
            ("rot180", cv2.ROTATE_180),
        ]

        if prompt:
            neg_list = [n for n in self.negative_prompts if n != prompt]
            names = self._dedup_names([prompt] + neg_list)
            for rot_name, rot_code in rot_specs:
                img_use = image_bgr if rot_code is None else cv2.rotate(image_bgr, rot_code)
                with self._lock:
                    raw = self._predict_raw_locked(img_use, names, imgsz=use_imgsz, conf=query_conf)
                cand_kept, _ = suppress_negative_detections(
                    raw,
                    {prompt},
                    set(neg_list),
                    iou_threshold=self.neg_suppress_iou,
                    containment_threshold=self.neg_suppress_containment,
                    negative_min_conf=self.neg_min_conf,
                )
                cand_kept = [d for d in cand_kept if float(d["confidence"]) >= use_conf]
                if cand_kept:
                    kept = self._unrotate_detections_to_orig(cand_kept, rot_code, (h_img, w_img))
                    tta_rotation = rot_name
                    break

            # 近距大物体特写兜底（例如 +12.5cm 拍白瓷大碗满屏只剩碗弧）：降阈值 + 同义词补检 1 次
            if not kept:
                closeup_synonyms: dict[str, list[str]] = {
                    "bowl": ["bowl", "white bowl", "ceramic bowl", "dish", "cup"],
                    "banana": ["banana", "yellow banana", "fruit"],
                    "zucchini": ["zucchini", "cucumber", "green vegetable"],
                    "crumpled paper ball": ["crumpled paper ball", "paper ball", "white paper", "tissue"],
                    "yellow cube": ["yellow cube", "yellow block", "cube"],
                }
                syn_list = closeup_synonyms.get(prompt.lower(), [prompt])
                syn_set = set(syn_list)
                syn_neg = [n for n in self.negative_prompts if n not in syn_set]
                syn_names = self._dedup_names(syn_list + syn_neg)
                low_conf = min(0.14, use_conf)
                with self._lock:
                    raw_syn = self._predict_raw_locked(image_bgr, syn_names, imgsz=use_imgsz, conf=low_conf)
                cand_syn, _ = suppress_negative_detections(
                    raw_syn,
                    syn_set,
                    set(syn_neg),
                    iou_threshold=self.neg_suppress_iou,
                    containment_threshold=self.neg_suppress_containment,
                    negative_min_conf=self.neg_min_conf,
                )
                cand_syn = [d for d in cand_syn if float(d["confidence"]) >= low_conf]
                if cand_syn:
                    for d in cand_syn:
                        d["label"] = prompt
                        d["class_name"] = prompt
                    kept = cand_syn
                    tta_rotation = "closeup_synonym"

        if not kept and fallback_all_positive:
            used_fallback = True
            names = self._dedup_names(self.positive_prompts + self.negative_prompts)
            pos_set = set(self.positive_prompts)
            neg_set = set(self.negative_prompts) - pos_set
            for rot_name, rot_code in rot_specs:
                img_use = image_bgr if rot_code is None else cv2.rotate(image_bgr, rot_code)
                with self._lock:
                    raw = self._predict_raw_locked(img_use, names, imgsz=use_imgsz, conf=query_conf)
                cand_kept, _ = suppress_negative_detections(
                    raw,
                    pos_set,
                    neg_set,
                    iou_threshold=self.neg_suppress_iou,
                    containment_threshold=self.neg_suppress_containment,
                    negative_min_conf=self.neg_min_conf,
                )
                cand_kept = [d for d in cand_kept if float(d["confidence"]) >= use_conf]
                if cand_kept:
                    kept = self._unrotate_detections_to_orig(cand_kept, rot_code, (h_img, w_img))
                    tta_rotation = rot_name
                    break
            if kept:
                # 兜底模式按最居中前景优先排序
                cx_img, cy_img = 0.5 * w_img, 0.5 * h_img
                diag = float(np.hypot(w_img, h_img))

                def _center_rank(det: dict[str, Any]) -> float:
                    x1, y1, x2, y2 = det["bbox_xyxy"]
                    d_center = float(np.hypot(0.5 * (x1 + x2) - cx_img, 0.5 * (y1 + y2) - cy_img)) / max(diag, 1.0)
                    return d_center - 0.25 * float(det["confidence"])

                kept.sort(key=_center_rank)
                matched_prompt = str(kept[0]["label"])
        else:
            kept.sort(key=lambda d: float(d["confidence"]), reverse=True)

        latency_ms = round((time.perf_counter() - t0) * 1000.0, 2)
        return {
            "ok": True,
            "latency_ms": latency_ms,
            "matched_prompt": matched_prompt,
            "used_fallback": used_fallback,
            "tta_rotation": tta_rotation,
            "detections": self._serialize_detections(kept, include_polygon=True, include_rle=True),
        }

    def health_info(self) -> dict[str, Any]:
        gpu_alloc_mb = 0.0
        gpu_res_mb = 0.0
        try:
            import torch

            if torch.cuda.is_available():
                gpu_alloc_mb = round(torch.cuda.memory_allocated() / (1024 * 1024), 1)
                gpu_res_mb = round(torch.cuda.memory_reserved() / (1024 * 1024), 1)
        except Exception:
            pass
        return {
            "ok": True,
            "ready": True,
            "weights_path": str(self.weights_path),
            "device": self.device,
            "half": self.half,
            "positive_count": len(self.positive_prompts),
            "negative_count": len(self.negative_prompts),
            "positive_prompts": list(self.positive_prompts),
            "negative_prompts": list(self.negative_prompts),
            "supports_containment_suppress": True,
            "supports_negative_boxes": True,
            "wrist_closeup_synonym_fallback": True,
            "gpu_memory_allocated_mb": gpu_alloc_mb,
            "gpu_memory_reserved_mb": gpu_res_mb,
        }


def _decode_image_from_payload(payload: dict[str, Any]) -> np.ndarray:
    b64_data = payload.get("image_jpeg_b64") or payload.get("png_b64") or payload.get("image_b64")
    if not b64_data or not isinstance(b64_data, str):
        raise ValueError("缺少 image_jpeg_b64 / png_b64 字段")
    buf = np.frombuffer(base64.b64decode(b64_data), dtype=np.uint8)
    img = cv2.imdecode(buf, cv2.IMREAD_COLOR)
    if img is None:
        raise ValueError("图像解码失败")
    return img


def make_handler(engine: OpenVocabYoloeEngine):
    class YoloeRequestHandler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, format: str, *args: Any) -> None:
            return

        def _send_json(self, code: int, obj: dict[str, Any]) -> None:
            body = json.dumps(obj, ensure_ascii=False, separators=(",", ":")).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self) -> None:
            if self.path.rstrip("/") == "/health":
                self._send_json(200, engine.health_info())
                return
            self._send_json(404, {"ok": False, "error": f"unknown route: {self.path}"})

        def do_POST(self) -> None:
            route = self.path.rstrip("/")
            if route not in ("/infer_wrist", "/infer_front"):
                self._send_json(404, {"ok": False, "error": f"unknown route: {self.path}"})
                return
            try:
                length = int(self.headers.get("Content-Length", "0"))
                raw = self.rfile.read(length) if length > 0 else b"{}"
                payload = json.loads(raw.decode("utf-8"))
                img = _decode_image_from_payload(payload)
                if route == "/infer_wrist":
                    res = engine.infer_wrist(
                        img,
                        target_prompt=str(payload.get("target_prompt", "")),
                        fallback_all_positive=bool(payload.get("fallback_all_positive", True)),
                        imgsz=payload.get("imgsz"),
                        conf=payload.get("conf"),
                    )
                else:
                    res = engine.infer_front(
                        img,
                        imgsz=payload.get("imgsz"),
                        conf=payload.get("conf"),
                        include_polygon=bool(payload.get("include_polygon", False)),
                        include_rle=bool(payload.get("include_rle", False)),
                    )
                self._send_json(200, res)
            except Exception as exc:
                self._send_json(400, {"ok": False, "error": str(exc)})

    return YoloeRequestHandler


def parse_args() -> argparse.Namespace:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--config", type=Path, default=DEFAULT_PROMPTS_YAML)
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=18875)
    ap.add_argument("--check-only", action="store_true", help="仅校验配置文件与权重路径，不加载模型")
    return ap.parse_args()


def main() -> int:
    args = parse_args()
    cfg = load_open_trash_config(args.config)
    weights = Path(str((cfg.get("model") or {}).get("weights_path", "")))
    if args.check_only:
        print(
            f"YOLOE SERVER CHECK OK: config={args.config.is_file()} weights={weights.is_file()} ({weights}) "
            f"pos={len(cfg['positive_prompts'])} neg={len(cfg['negative_prompts'])}",
            flush=True,
        )
        return 0 if weights.is_file() else 2

    engine = OpenVocabYoloeEngine(args.config)
    server = ThreadingHTTPServer((args.host, int(args.port)), make_handler(engine))
    print(
        f"[YOLOE-SERVER] listening on http://{args.host}:{args.port} "
        f"weights={engine.weights_path.name} pos={len(engine.positive_prompts)} neg={len(engine.negative_prompts)}",
        flush=True,
    )
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

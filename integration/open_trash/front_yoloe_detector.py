#!/usr/bin/env python3
"""开放词汇前视 RGB-D 检测流 + 3D 物理尺寸预筛 + 3D 锚点实例锁。

特点：
1. 订阅既有前视 RGB-D 中继流（默认 127.0.0.1:5606），复用 vision/perception_runtime/depth_filter.py。
2. 优先通过本机 HTTP (http://127.0.0.1:18875/infer_front) 复用常驻 YOLOE-11m-seg 服务（单份显存），
   也支持 --in-process 同进程直调。
3. 100% 向后兼容旧版 front_detector_state.json 顶层字段，并增量写出：
   - capture_ts_wall / capture_ts_mono（严格取自图像采帧时刻，供空间记忆库查历史 TF）
   - open_detections[]（含 track_id, label, confidence, body_xyz, bbox_xyxy, est_height_m, est_span_m）
4. 监听可选 approach_lock.json：激活时仅将落在跟踪锚点 ±lock_radius_m 且 label 匹配的唯一实例
   暴露到兼容旧版的 targets[] 中（class_name = expose_as_class，默认 "open_target"），
   彻底杜绝同类多垃圾入框导致冻结脚本 go2_look_move_object.py 横跳。
"""
from __future__ import annotations

import argparse
import base64
import json
import math
import os
from pathlib import Path
import signal
import sys
import time
from typing import Any
import urllib.error
import urllib.request

import cv2
import numpy as np
import yaml

OPEN_TRASH_DIR = Path(__file__).resolve().parent
INTEGRATION_DIR = OPEN_TRASH_DIR.parent
REPO_ROOT = INTEGRATION_DIR.parent
NAVIGATION_DIR = REPO_ROOT / "navigation"
for _p in (REPO_ROOT, NAVIGATION_DIR, INTEGRATION_DIR):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from integration.camera_mount import CameraMount  # noqa: E402
from integration.dashboard_telemetry import DashboardPublisher  # noqa: E402
from integration.network_rgbd_source import TcpRgbdSource  # noqa: E402
from vision.depth_foreground_detector import (  # noqa: E402
    UNKNOWN_OBJECT_LABEL,
    DepthForegroundConfig,
    detect_depth_foreground_objects,
    merge_semantic_and_depth_detections,
)
from vision.open_vocab_yoloe_server import (  # noqa: E402
    DEFAULT_PROMPTS_YAML,
    decode_mask_packbits_zlib_b64,
    load_open_trash_config,
)
from vision.perception_runtime.depth_filter import DepthFilter  # noqa: E402
from vision.perception_runtime.models import CameraIntrinsics, RawDetection  # noqa: E402


def atomic_write_json(path: Path, payload: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(payload, ensure_ascii=False) + "\n", encoding="utf-8")
    tmp.replace(path)


class OpenTrackAssigner:
    """轻量 3D 机体坐标多目标 ID 分配与平滑跟踪器。"""

    def __init__(self, match_radius_m: float = 0.22, ttl_s: float = 1.2, ema_alpha: float = 0.65) -> None:
        self.match_radius_m = float(match_radius_m)
        self.ttl_s = float(ttl_s)
        self.ema_alpha = float(ema_alpha)
        self._next_id = 1
        self._tracks: list[dict[str, Any]] = []

    def update(self, dets: list[dict[str, Any]], now_mono: float) -> list[dict[str, Any]]:
        self._tracks = [tr for tr in self._tracks if (now_mono - tr["last_seen_mono"]) <= self.ttl_s]
        used_idx: set[int] = set()
        out: list[dict[str, Any]] = []

        for d in dets:
            label = str(d["label"])
            bx, by, bz = [float(v) for v in d["body_xyz"]]
            best_i = None
            best_dist = self.match_radius_m
            for idx, tr in enumerate(self._tracks):
                if idx in used_idx or tr["label"] != label:
                    continue
                dist = math.hypot(bx - tr["bx"], by - tr["by"])
                if dist <= best_dist:
                    best_dist = dist
                    best_i = idx
            if best_i is not None:
                tr = self._tracks[best_i]
                a = self.ema_alpha
                tr["bx"] = a * bx + (1.0 - a) * tr["bx"]
                tr["by"] = a * by + (1.0 - a) * tr["by"]
                tr["bz"] = a * bz + (1.0 - a) * tr["bz"]
                tr["last_seen_mono"] = now_mono
                used_idx.add(best_i)
                tid = tr["track_id"]
            else:
                tid = f"trk_{self._next_id:04d}"
                self._next_id += 1
                tr = {
                    "track_id": tid,
                    "label": label,
                    "bx": bx,
                    "by": by,
                    "bz": bz,
                    "last_seen_mono": now_mono,
                }
                self._tracks.append(tr)
                used_idx.add(len(self._tracks) - 1)

            item = dict(d)
            item["track_id"] = tid
            item["body_xyz"] = [round(tr["bx"], 4), round(tr["by"], 4), round(tr["bz"], 4)]
            item["body_x"] = round(tr["bx"], 4)
            item["body_y"] = round(tr["by"], 4)
            item["body_z"] = round(tr["bz"], 4)
            out.append(item)

        out.sort(key=lambda x: (x["body_x"], -float(x["confidence"])))
        return out


class ApproachLockFilter:
    """3D 锚点实例锁：在靠近阶段将唯一锁定实例映射为 expose_as_class，屏蔽旁边所有同类/异类垃圾。"""

    def __init__(self, *, lost_timeout_s: float = 0.45, ema_alpha: float = 0.65) -> None:
        self.lost_timeout_s = float(lost_timeout_s)
        self.ema_alpha = float(ema_alpha)
        self._last_lock_sig: tuple[Any, ...] | None = None
        self._tracked_xy: tuple[float, float] | None = None
        self._last_hit_mono: float = 0.0
        self._hit_count: int = 0

    @staticmethod
    def read_lock_file(path: Path | None) -> dict[str, Any] | None:
        if path is None or not path.is_file():
            return None
        try:
            doc = json.loads(path.read_text(encoding="utf-8"))
        except Exception:
            return None
        if not isinstance(doc, dict) or not bool(doc.get("active", False)):
            return None
        updated_at = doc.get("updated_at")
        max_age_s = float(doc.get("max_lock_age_s", 120.0))
        if isinstance(updated_at, (int, float)) and float(updated_at) > 1e9:
            if (time.time() - float(updated_at)) > max_age_s:
                return None
        return doc

    def filter_targets(
        self,
        open_dets: list[dict[str, Any]],
        lock_doc: dict[str, Any] | None,
        now_mono: float,
    ) -> list[dict[str, Any]]:
        """返回写入 front_detector_state.json 的兼容旧版 targets[] 列表。"""
        if not lock_doc or not bool(lock_doc.get("active", False)):
            self._last_lock_sig = None
            self._tracked_xy = None
            self._hit_count = 0
            return [self._to_legacy_target(d, d["label"]) for d in open_dets]

        target_label = str(lock_doc.get("target_label", "")).strip()
        fallback_label = str(lock_doc.get("fallback_label", "")).strip()
        allowed_labels = {lbl for lbl in (target_label, fallback_label) if lbl}
        # 默认启用 3D 空间位置锁（解耦类别名），彻底根治远距错判/靠近中途类别横跳导致目标变 NONE
        match_any_class = bool(lock_doc.get("match_any_class", True))
        anchor_xyz = lock_doc.get("anchor_body_xyz") or [0.0, 0.0, 0.0]
        anchor_xy = (float(anchor_xyz[0]), float(anchor_xyz[1]))
        radius_m = float(lock_doc.get("lock_radius_m", 0.25))
        expose_as = str(lock_doc.get("expose_as_class", "open_target")).strip() or "open_target"
        allow_reacquire = bool(lock_doc.get("allow_reacquire", True))
        reacquire_timeout_s = float(lock_doc.get("reacquire_timeout_s", self.lost_timeout_s))
        updated_at = lock_doc.get("updated_at")
        sig = (
            target_label,
            fallback_label,
            match_any_class,
            round(anchor_xy[0], 3),
            round(anchor_xy[1], 3),
            round(radius_m, 3),
            expose_as,
            updated_at,
        )

        if sig != self._last_lock_sig:
            self._last_lock_sig = sig
            self._tracked_xy = anchor_xy
            self._last_hit_mono = now_mono
            self._hit_count = 0

        lost_age_s = max(0.0, float(now_mono) - float(self._last_hit_mono))
        ref_xy = self._tracked_xy if self._tracked_xy is not None else anchor_xy
        if lost_age_s > self.lost_timeout_s:
            # 丢帧超时后重置回锁文件声明锚点
            ref_xy = anchor_xy
            self._tracked_xy = anchor_xy

        def _label_ok(det: dict[str, Any]) -> bool:
            if match_any_class:
                return True
            if not allowed_labels:
                return True
            return str(det.get("label", "")) in allowed_labels

        def _rank_score(det: dict[str, Any], dist_m: float) -> float:
            # 距离优先；同等距离下语义 YOLOE 优先于深度几何，原标签仅小幅加分，绝不排斥换类的同一物体
            lbl = str(det.get("label", ""))
            is_depth_only = (lbl == UNKNOWN_OBJECT_LABEL) or (str(det.get("source", "")) == "depth_geom")
            bonus = 0.0
            if not is_depth_only:
                bonus -= 0.04
            if lbl in allowed_labels and lbl != UNKNOWN_OBJECT_LABEL:
                bonus -= 0.03
            return float(dist_m) + bonus

        best_det: dict[str, Any] | None = None
        best_rank = float("inf")
        for d in open_dets:
            if not _label_ok(d):
                continue
            bx, by = float(d["body_x"]), float(d["body_y"])
            dist = math.hypot(bx - ref_xy[0], by - ref_xy[1])
            if dist <= radius_m:
                rk = _rank_score(d, dist)
                if rk < best_rank:
                    best_rank = rk
                    best_det = d

        # 扇扫转头/巡检刹停惯性偏移重捕获：
        # 当首帧即因刹停位移偏出锚点圈 (_hit_count == 0) 或连续丢帧超过 reacquire_timeout_s（底盘原地扇扫导致静止物体
        # 在机体坐标系沿圆弧旋转出 radius_m），按极径环守恒 |r - r_anchor| <= max(0.45, 0.45*r_anchor) 重新吸附目标。
        if best_det is None and allow_reacquire and (match_any_class or allowed_labels) and (
            self._hit_count == 0 or lost_age_s >= reacquire_timeout_s
        ):
            r_anchor = math.hypot(anchor_xy[0], anchor_xy[1])
            max_radial_diff = max(0.45, 0.45 * r_anchor)
            best_score = float("inf")
            for d in open_dets:
                if not _label_ok(d):
                    continue
                bx, by = float(d["body_x"]), float(d["body_y"])
                r_cur = math.hypot(bx, by)
                radial_diff = abs(r_cur - r_anchor)
                if radial_diff > max_radial_diff:
                    continue
                euclid = math.hypot(bx - anchor_xy[0], by - anchor_xy[1])
                # 启用 match_any_class 后限制横向欧氏跨度，防止跨半个视野吸错到同半径的旁边物体
                if match_any_class:
                    is_same_lbl = bool(allowed_labels) and (str(d.get("label", "")) in allowed_labels)
                    max_euclid = max(0.65, 0.55 * r_anchor) if is_same_lbl else max(0.50, 0.45 * r_anchor)
                    if euclid > max_euclid:
                        continue
                score = _rank_score(d, radial_diff + 0.35 * euclid)
                if score < best_score:
                    best_score = score
                    best_det = d
            if best_det is not None:
                self._tracked_xy = (float(best_det["body_x"]), float(best_det["body_y"]))
                ref_xy = self._tracked_xy

        if best_det is None:
            return []

        # 平滑更新当前跟踪锚点，支持机器狗靠近过程中锚点平滑前移
        a = self.ema_alpha
        self._tracked_xy = (
            a * float(best_det["body_x"]) + (1.0 - a) * ref_xy[0],
            a * float(best_det["body_y"]) + (1.0 - a) * ref_xy[1],
        )
        self._last_hit_mono = now_mono
        self._hit_count += 1
        return [self._to_legacy_target(best_det, expose_as)]

    @staticmethod
    def _to_legacy_target(det: dict[str, Any], class_name: str) -> dict[str, Any]:
        return {
            "class_name": str(class_name),
            "confidence": round(float(det["confidence"]), 4),
            "body_x": round(float(det["body_x"]), 4),
            "body_y": round(float(det["body_y"]), 4),
            "body_z": round(float(det["body_z"]), 4),
            "bearing_deg": round(float(det["bearing_deg"]), 3),
            "depth_m": round(float(det["depth_m"]), 4),
            "mask_pixels": int(det.get("mask_pixels", 0)),
            "bbox_xyxy": [int(v) for v in det["bbox_xyxy"]],
            "source_label": str(det["label"]),
            "source": str(det.get("source", "yoloe")),
            "depth_verified": bool(det.get("depth_verified", False)),
            "track_id": str(det.get("track_id", "")),
        }


DEFAULT_RL_BRIDGE_STATE = Path(os.environ.get("GO2_RL_BRIDGE_STATE_FILE", "/tmp/go2_rl_bridge_state.json"))


def read_live_imu_pitch_deg(
    state_file: Path | None = None,
    *,
    max_age_s: float = 1.5,
    max_abs_deg: float = 12.0,
) -> float | None:
    """只读读取本机 RL 桥接状态中的实时 IMU 俯仰角 pitch_deg（REP-103: 正值低头、负值抬头）。"""
    path = Path(state_file) if state_file is not None else DEFAULT_RL_BRIDGE_STATE
    if not path.is_file():
        return None
    try:
        doc = json.loads(path.read_text(encoding="utf-8"))
        if not isinstance(doc, dict) or not doc.get("lowstate_fresh"):
            return None
        wall_ts = float(doc.get("wall_ts", 0.0))
        age = time.time() - wall_ts
        if not (0.0 <= age <= float(max_age_s)):
            return None
        pitch = doc.get("pitch_deg")
        if not isinstance(pitch, (int, float)) or not math.isfinite(float(pitch)):
            return None
        return max(-float(max_abs_deg), min(float(max_abs_deg), float(pitch)))
    except Exception:
        return None


def compute_pitch_compensated_mount(
    base_mount: CameraMount,
    imu_pitch_deg: float | None,
    *,
    min_pitch_down_deg: float = 25.0,
    max_pitch_down_deg: float = 55.0,
) -> CameraMount:
    """结合实时机身俯仰角动态修正相机下俯角：pitch>0(低头)增大下俯角，pitch<0(抬头)减小下俯角。"""
    if imu_pitch_deg is None or not math.isfinite(float(imu_pitch_deg)):
        return base_mount
    eff_pitch = max(
        float(min_pitch_down_deg),
        min(float(max_pitch_down_deg), float(base_mount.pitch_down_deg) + float(imu_pitch_deg)),
    )
    return CameraMount(
        forward_offset_m=base_mount.forward_offset_m,
        lateral_offset_m=base_mount.lateral_offset_m,
        height_m=base_mount.height_m,
        pitch_down_deg=eff_pitch,
    )


def apply_physical_filter_3d_detailed(
    raw_items: list[dict[str, Any]],
    depth_m: np.ndarray,
    intrinsics: CameraIntrinsics,
    depth_filter: DepthFilter,
    camera_mount: CameraMount,
    phys_cfg: dict[str, Any],
) -> tuple[list[dict[str, Any]], list[dict[str, Any]]]:
    """结合 DepthFilter 与 CameraMount 完成 3D 机体坐标解算及物理高度/跨度过滤，同时返回被滤原因。"""
    min_depth = float(phys_cfg.get("min_depth_m", 0.32))
    max_depth = float(phys_cfg.get("max_depth_m", 2.60))
    min_h = float(phys_cfg.get("min_height_above_ground_m", -0.06))
    max_h = float(phys_cfg.get("max_height_above_ground_m", 0.24))
    max_span = float(phys_cfg.get("max_horizontal_span_m", 0.38))
    per_class_dims = phys_cfg.get("per_class_max_dims") or {}

    h_img, w_img = int(depth_m.shape[0]), int(depth_m.shape[1])
    accepted_out: list[dict[str, Any]] = []
    dropped_out: list[dict[str, Any]] = []

    for idx, d in enumerate(raw_items):
        x1, y1, x2, y2 = [int(v) for v in d["bbox_xyxy"]]
        lbl = str(d["label"])
        conf = round(float(d["confidence"]), 4)
        mask_bool = d.get("mask_bool")
        if mask_bool is None and d.get("mask_packbits_zlib_b64"):
            mask_bool = decode_mask_packbits_zlib_b64(d["mask_packbits_zlib_b64"], (h_img, w_img))
        if mask_bool is None:
            dropped_out.append({"label": lbl, "confidence": conf, "bbox_xyxy": [x1, y1, x2, y2], "reason": "缺少掩膜"})
            continue
        raw_det = RawDetection(
            instance_id=idx,
            class_id=idx,
            class_name=lbl,
            confidence=float(d["confidence"]),
            bbox_xyxy=(x1, y1, x2, y2),
            mask=mask_bool,
        )
        m3d = depth_filter.measure(raw_det, depth_m, intrinsics)
        if m3d.position_camera_m is None or m3d.depth_m is None or m3d.bearing_deg is None:
            dropped_out.append({"label": lbl, "confidence": conf, "bbox_xyxy": [x1, y1, x2, y2], "reason": "深度无效"})
            continue
        d_val = float(m3d.depth_m)
        if not (min_depth <= d_val <= max_depth):
            dropped_out.append({
                "label": lbl, "confidence": conf, "bbox_xyxy": [x1, y1, x2, y2],
                "distance_m": round(d_val, 3), "bearing_deg": round(float(m3d.bearing_deg), 1),
                "reason": f"距离超限({d_val:.2f}m)",
            })
            continue
        bx, by, bz = camera_mount.optical_to_body(
            (float(m3d.position_camera_m[0]), float(m3d.position_camera_m[1]), float(m3d.position_camera_m[2]))
        )
        if not (0.22 <= bx <= max_depth + 0.30 and abs(by) <= 1.85):
            dropped_out.append({
                "label": lbl, "confidence": conf, "bbox_xyxy": [x1, y1, x2, y2],
                "distance_m": round(d_val, 3), "bearing_deg": round(float(m3d.bearing_deg), 1),
                "reason": f"位置越界(x={bx:.2f},y={by:+.2f})",
            })
            continue

        dims = m3d.dimensions_m
        if dims is not None and len(dims) == 3 and all(math.isfinite(float(v)) for v in dims):
            sorted_dims = sorted(float(v) for v in dims)
            est_span = max(sorted_dims[2], float(m3d.apparent_size_m or 0.0))
            est_height = max(float(bz), sorted_dims[0])
        else:
            est_span = float(m3d.apparent_size_m or 0.0)
            est_height = float(bz)

        cls_lim = per_class_dims.get(lbl) if isinstance(per_class_dims, dict) else None
        eff_max_h = float(cls_lim.get("max_height_above_ground_m", max_h)) if isinstance(cls_lim, dict) else max_h
        eff_max_span = float(cls_lim.get("max_horizontal_span_m", max_span)) if isinstance(cls_lim, dict) else max_span

        if est_height < min_h or est_height > eff_max_h:
            dropped_out.append({
                "label": lbl, "confidence": conf, "bbox_xyxy": [x1, y1, x2, y2],
                "distance_m": round(d_val, 3), "bearing_deg": round(float(m3d.bearing_deg), 1),
                "reason": f"高度过滤(h={est_height:.2f}m>{eff_max_h:.2f}m)",
            })
            continue
        if est_span > eff_max_span:
            dropped_out.append({
                "label": lbl, "confidence": conf, "bbox_xyxy": [x1, y1, x2, y2],
                "distance_m": round(d_val, 3), "bearing_deg": round(float(m3d.bearing_deg), 1),
                "reason": f"尺寸过宽({est_span:.2f}m>{eff_max_span:.2f}m)",
            })
            continue

        accepted_out.append(
            {
                "label": lbl,
                "confidence": conf,
                "body_xyz": [round(float(bx), 4), round(float(by), 4), round(float(bz), 4)],
                "body_x": round(float(bx), 4),
                "body_y": round(float(by), 4),
                "body_z": round(float(bz), 4),
                "bearing_deg": round(float(m3d.bearing_deg), 3),
                "depth_m": round(d_val, 4),
                "mask_pixels": int(m3d.mask_pixels),
                "bbox_xyxy": [x1, y1, x2, y2],
                "est_height_m": round(float(est_height), 4),
                "est_span_m": round(float(est_span), 4),
            }
        )
    return accepted_out, dropped_out


def apply_physical_filter_3d(
    raw_items: list[dict[str, Any]],
    depth_m: np.ndarray,
    intrinsics: CameraIntrinsics,
    depth_filter: DepthFilter,
    camera_mount: CameraMount,
    phys_cfg: dict[str, Any],
) -> list[dict[str, Any]]:
    accepted, _dropped = apply_physical_filter_3d_detailed(
        raw_items, depth_m, intrinsics, depth_filter, camera_mount, phys_cfg
    )
    return accepted


def _call_yoloe_front_http(
    url: str,
    color_bgr: np.ndarray,
    *,
    imgsz: int,
    conf: float,
    timeout_s: float = 2.0,
) -> tuple[list[dict[str, Any]], list[dict[str, Any]]]:
    ok_enc, jpg = cv2.imencode(".jpg", color_bgr, [cv2.IMWRITE_JPEG_QUALITY, 88])
    if not ok_enc:
        return [], []
    body = json.dumps(
        {
            "image_jpeg_b64": base64.b64encode(jpg.tobytes()).decode("ascii"),
            "imgsz": int(imgsz),
            "conf": float(conf),
            "include_polygon": False,
            "include_rle": False,
        },
        separators=(",", ":"),
    ).encode("utf-8")
    req = urllib.request.Request(
        url,
        data=body,
        headers={"Content-Type": "application/json"},
        method="POST",
    )
    with urllib.request.urlopen(req, timeout=timeout_s) as resp:
        data = json.loads(resp.read().decode("utf-8"))
    if not data.get("ok"):
        return [], []
    return list(data.get("detections") or []), list(data.get("negative_boxes") or [])


def _load_depth_filter_config() -> dict[str, Any]:
    cfg_path = REPO_ROOT / "vision" / "configs" / "runtime.yaml"
    doc = yaml.safe_load(cfg_path.read_text(encoding="utf-8")) or {}
    # 融合 dog profile 默认值
    profiles = doc.get("profiles") or {}
    dog_prof = dict(profiles.get("dog") or {})
    merged = dict(doc)
    merged["profile"] = dog_prof
    return merged


def parse_args() -> argparse.Namespace:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--prompts-config", type=Path, default=DEFAULT_PROMPTS_YAML)
    ap.add_argument("--vision-url", default="http://127.0.0.1:18875/infer_front", help="常驻 YOLOE 服务的 /infer_front 地址")
    ap.add_argument("--in-process", action="store_true", help="同进程加载 YOLOE（不走 HTTP；默认走 --vision-url 节省显存）")
    ap.add_argument("--rgbd-host", default=os.environ.get("GO2_RGBD_HOST", "127.0.0.1"))
    ap.add_argument("--rgbd-port", type=int, default=5606)
    ap.add_argument("--rgbd-timeout", type=float, default=5.0)
    ap.add_argument("--camera-forward-offset", type=float, default=0.179)
    ap.add_argument("--camera-lateral-offset", type=float, default=-0.009)
    ap.add_argument("--camera-height", type=float, default=0.399)
    ap.add_argument("--camera-pitch-down-deg", type=float, default=40.34)
    ap.add_argument("--state-file", type=Path, required=True, help="实时最新帧检测状态 JSON 路径")
    ap.add_argument("--lock-file", type=Path, default=None, help="可选 approach_lock.json 路径（激活 3D 实例锁）")
    ap.add_argument("--ready-file", type=Path, default=None, help="首帧完成后写入的就绪标记")
    ap.add_argument("--check-only", action="store_true", help="仅校验参数与配置文件")
    return ap.parse_args()


def main() -> int:
    args = parse_args()
    prompts_cfg = load_open_trash_config(args.prompts_config)
    if args.check_only:
        print(
            f"FRONT YOLOE DETECTOR CHECK OK: prompts={args.prompts_config.is_file()} "
            f"pos={len(prompts_cfg['positive_prompts'])} neg={len(prompts_cfg['negative_prompts'])} "
            f"rgbd={args.rgbd_host}:{args.rgbd_port} mode={'in_process' if args.in_process else args.vision_url}",
            flush=True,
        )
        return 0

    stop_requested = False

    def _on_signal(_sig, _frame) -> None:
        nonlocal stop_requested
        stop_requested = True

    signal.signal(signal.SIGINT, _on_signal)
    signal.signal(signal.SIGTERM, _on_signal)

    local_engine = None
    if args.in_process:
        from vision.open_vocab_yoloe_server import OpenVocabYoloeEngine

        local_engine = OpenVocabYoloeEngine(args.prompts_config)

    depth_filter = DepthFilter(_load_depth_filter_config())
    camera_mount = CameraMount(
        forward_offset_m=args.camera_forward_offset,
        lateral_offset_m=args.camera_lateral_offset,
        height_m=args.camera_height,
        pitch_down_deg=args.camera_pitch_down_deg,
    )
    phys_cfg = prompts_cfg.get("physical_filter_3d") or {}
    model_cfg = prompts_cfg.get("model") or {}
    thr_cfg = prompts_cfg.get("thresholds") or {}
    front_imgsz = int(model_cfg.get("front_imgsz", 640))
    front_conf = float(thr_cfg.get("front_conf", 0.30))

    tracker = OpenTrackAssigner()
    lock_filter = ApproachLockFilter()
    dashboard = DashboardPublisher()
    depth_fg_enabled = os.environ.get("GO2_DEPTH_FOREGROUND_ENABLE", "1").strip().lower() not in ("0", "false", "no", "off")
    depth_fg_cfg = DepthForegroundConfig(
        enabled=depth_fg_enabled,
        min_depth_m=max(0.32, float(phys_cfg.get("min_depth_m", 0.35))),
        max_height_m=min(0.24, float(phys_cfg.get("max_height_above_ground_m", 0.23))),
        max_span_m=min(0.36, float(phys_cfg.get("max_horizontal_span_m", 0.34))),
    )

    camera = TcpRgbdSource(
        host=args.rgbd_host,
        port=int(args.rgbd_port),
        timeout_s=float(args.rgbd_timeout),
    )

    seq = 0
    ready_written = False
    camera_started = False
    last_diag_log = 0.0
    try:
        while not stop_requested:
            try:
                if not camera_started:
                    camera.start()
                    camera_started = True
                frame = camera.read()
                capture_ts_wall = time.time()
                capture_ts_mono = time.monotonic()
            except Exception as err:
                camera_started = False
                seq += 1
                atomic_write_json(
                    args.state_file,
                    {
                        "seq": seq,
                        "wall_s": time.time(),
                        "capture_ts_wall": time.time(),
                        "capture_ts_mono": time.monotonic(),
                        "camera_ok": False,
                        "error": str(err),
                        "targets": [],
                        "open_detections": [],
                    },
                )
                try:
                    camera.stop()
                except Exception:
                    pass
                time.sleep(0.4)
                continue

            inf_t0 = time.perf_counter()
            neg_boxes: list[dict[str, Any]] = []
            try:
                if local_engine is not None:
                    res = local_engine.infer_front(frame.color_bgr, imgsz=front_imgsz, conf=front_conf)
                    raw_items = list(res.get("detections") or [])
                    neg_boxes = list(res.get("negative_boxes") or [])
                else:
                    raw_items, neg_boxes = _call_yoloe_front_http(
                        args.vision_url,
                        frame.color_bgr,
                        imgsz=front_imgsz,
                        conf=front_conf,
                    )
            except (OSError, urllib.error.URLError, ValueError, TimeoutError) as err:
                print(f"[FRONT-YOLOE WARN] 视觉服务请求失败: {err}", file=sys.stderr, flush=True)
                raw_items = []
                neg_boxes = []
            inf_s = time.perf_counter() - inf_t0

            imu_pitch_deg = read_live_imu_pitch_deg()
            eff_mount = compute_pitch_compensated_mount(camera_mount, imu_pitch_deg)
            phys_dets, dropped_dets = apply_physical_filter_3d_detailed(
                raw_items,
                frame.aligned_depth_m,
                frame.intrinsics,
                depth_filter,
                eff_mount,
                phys_cfg,
            )
            depth_proposals, depth_diag = detect_depth_foreground_objects(
                frame.aligned_depth_m,
                frame.intrinsics,
                eff_mount,
                cfg=depth_fg_cfg,
                negative_boxes=neg_boxes,
            )
            fused_dets = merge_semantic_and_depth_detections(phys_dets, depth_proposals)
            now_m = time.monotonic()
            if (raw_items or dropped_dets or depth_proposals) and (now_m - last_diag_log) >= 2.0:
                last_diag_log = now_m
                drop_brief = ", ".join(f"{x['label']}:{x['reason']}" for x in dropped_dets[:4])
                pitch_note = (
                    f" 俯仰补偿={imu_pitch_deg:+.1f}°(有效下俯={eff_mount.pitch_down_deg:.1f}°)"
                    if imu_pitch_deg is not None
                    else ""
                )
                plane_note = f" 深度前景={len(depth_proposals)}(地平面={'OK' if depth_diag.get('plane_fitted') else '回退'})"
                print(
                    f"[前视视觉] 语义原始={len(raw_items)} 通过3D={len(phys_dets)} "
                    f"过滤={len(dropped_dets)}{plane_note}{pitch_note}" + (f" ({drop_brief})" if drop_brief else ""),
                    flush=True,
                )
            open_dets = tracker.update(fused_dets, capture_ts_mono)
            lock_doc = lock_filter.read_lock_file(args.lock_file)
            compat_targets = lock_filter.filter_targets(open_dets, lock_doc, capture_ts_mono)

            seq += 1
            payload = {
                "seq": seq,
                "wall_s": time.time(),
                "capture_ts_wall": capture_ts_wall,
                "capture_ts_mono": capture_ts_mono,
                "frame_ts_ms": float(getattr(frame, "timestamp_ms", 0.0)),
                "camera_ok": True,
                "approach_lock_active": bool(lock_doc is not None),
                "depth_plane_fitted": bool(depth_diag.get("plane_fitted", False)),
                "depth_proposals_count": len(depth_proposals),
                "targets": compat_targets,
                "open_detections": [
                    {
                        "track_id": d["track_id"],
                        "label": d["label"],
                        "confidence": d["confidence"],
                        "body_xyz": d["body_xyz"],
                        "bbox_xyxy": d["bbox_xyxy"],
                        "est_height_m": d["est_height_m"],
                        "est_span_m": d["est_span_m"],
                        "source": str(d.get("source", "yoloe")),
                        "depth_verified": bool(d.get("depth_verified", False)),
                    }
                    for d in open_dets
                ],
            }
            atomic_write_json(args.state_file, payload)
            if not ready_written and args.ready_file is not None:
                atomic_write_json(args.ready_file, {"ready": True, "wall_s": time.time(), "seq": seq})
                ready_written = True

            try:
                dash_dets = [
                    {
                        "class_name": d["label"],
                        "confidence": d["confidence"],
                        "bbox_xyxy": d["bbox_xyxy"],
                        "accepted": True,
                        "distance_m": d["depth_m"],
                        "bearing_deg": d["bearing_deg"],
                    }
                    for d in open_dets
                ]
                for dr in dropped_dets[:6]:
                    dash_dets.append(
                        {
                            "class_name": dr["label"],
                            "confidence": dr["confidence"],
                            "bbox_xyxy": dr["bbox_xyxy"],
                            "accepted": False,
                            "distance_m": dr.get("distance_m"),
                            "bearing_deg": dr.get("bearing_deg"),
                            "reject_reason": dr.get("reason", "已过滤"),
                        }
                    )
                dashboard.publish(
                    {
                        "kind": "trash",
                        "frame_id": int(getattr(frame, "frame_id", seq)),
                        "camera_timestamp_ms": float(getattr(frame, "timestamp_ms", 0.0)),
                        "width": int(frame.color_bgr.shape[1]),
                        "height": int(frame.color_bgr.shape[0]),
                        "state": "approach" if lock_doc is not None else "search",
                        "inference_s": float(inf_s),
                        "detections": dash_dets,
                    }
                )
            except Exception:
                pass
    finally:
        try:
            camera.stop()
        except Exception:
            pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

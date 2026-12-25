#!/usr/bin/env python3
"""纯只读前视三类物体 RGB-D 检测流服务（运行于 conda isaaclab 环境）。

仅加载一次 ``vision/weights/best.pt``，持续从无线前视 RGB-D 中继（``127.0.0.1:5606``）
或板端（``192.168.123.117:5601``）读取对齐帧，将深度校验通过的地面三类物体
（``yellow_cube`` / ``zucchini`` / ``bowl``）转换为 Go2/PiPER-L 同轴机体坐标
``(body_x, body_y, body_z)`` 与方位角 ``bearing_deg``，原子写入 ``--state-file``
供 ROS 2 50Hz 控制器（``go2_look_move_object.py``）与三物任务编排器消费。

绝不发布任何 ROS 话题、CAN 帧或 Unitree Sport 运动指令。
"""

from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import signal
import sys
import time
from typing import Any

import numpy as np

INTEGRATION_DIR = Path(__file__).resolve().parent
REPO_ROOT = INTEGRATION_DIR.parent
NAVIGATION_DIR = REPO_ROOT / "navigation"
for _p in (REPO_ROOT, NAVIGATION_DIR, INTEGRATION_DIR):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from integration.camera_mount import CameraMount  # noqa: E402
from integration.dashboard_telemetry import DashboardPublisher  # noqa: E402
from integration.network_rgbd_source import TcpRgbdSource  # noqa: E402
from integration.pickup_watch_policy import MISSION_CLASSES  # noqa: E402


def atomic_write_json(path: Path, payload: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(payload, ensure_ascii=False) + "\n", encoding="utf-8")
    tmp.replace(path)


UNIFIED_REAL_WEIGHTS = REPO_ROOT / "vision" / "weights" / "go2_real_unified_yolo11m_seg.pt"
LEGACY_FRONT_WEIGHTS = REPO_ROOT / "vision" / "weights" / "best.pt"
AUX_ZUCCHINI_WEIGHTS = (
    REPO_ROOT / "manipulation" / "runtime" / "perception_runtime_v1" / "weights" / "paper_objects_dev_best.pt"
)


def resolve_default_front_model() -> Path:
    """默认优先加载实机微调的三类统一模型；设置 GO2_USE_LEGACY_FRONT_YOLO=1 可一键退回旧 best.pt。"""
    if os.environ.get("GO2_USE_LEGACY_FRONT_YOLO", "0").strip() != "1" and UNIFIED_REAL_WEIGHTS.is_file():
        return UNIFIED_REAL_WEIGHTS
    return LEGACY_FRONT_WEIGHTS


def extract_accepted_body_targets(
    detections: list[Any],
    camera_mount: CameraMount,
    *,
    allowed_classes: set[str] | None = None,
    min_body_x_m: float = 0.25,
    max_body_x_m: float = 2.60,
    max_abs_body_y_m: float = 1.60,
    max_cube_aspect_ratio: float = 2.60,
    cube_body_z_range_m: tuple[float, float] = (-0.35, 0.35),
    max_cube_apparent_size_m: float = 0.15,
) -> list[dict[str, Any]]:
    """将 PerceptionRuntime 输出过滤并转换为机体坐标目标列表（按距离由近到远排序）。"""
    out: list[dict[str, Any]] = []
    for item in detections:
        if not bool(getattr(item, "accepted", False)):
            continue
        cls_name = str(getattr(item, "class_name", ""))
        if allowed_classes is not None and cls_name not in allowed_classes:
            continue
        pos_cam = getattr(item, "position_camera_m", None)
        bearing = getattr(item, "bearing_deg", None)
        depth_m = getattr(item, "depth_m", None)
        if pos_cam is None or bearing is None or depth_m is None:
            continue
        if not (all(math.isfinite(float(v)) for v in pos_cam) and math.isfinite(float(bearing)) and math.isfinite(float(depth_m))):
            continue
        bx, by, bz = camera_mount.optical_to_body(
            (float(pos_cam[0]), float(pos_cam[1]), float(pos_cam[2]))
        )
        if not (min_body_x_m <= bx <= max_body_x_m and abs(by) <= max_abs_body_y_m):
            continue
        bbox = getattr(item, "bbox_xyxy", None)
        depth_verified = bool(getattr(item, "depth_verified", False))
        apparent_size_m = getattr(item, "apparent_size_m", None)

        # 第二层无 TF 视觉几何门禁（黄篮已由 SLAM map 0.80m 禁区兜底；此处保持温和阈值，
        # 仅拦细长篮条与超大/极高伪检，容忍背臂站立/慢转时的 pitch 晃动与近距 rgb_only_near 偶发退化）
        if cls_name == "yellow_cube":
            if not (cube_body_z_range_m[0] <= float(bz) <= cube_body_z_range_m[1]):
                continue
            if bbox is not None and len(bbox) >= 4:
                bw = float(bbox[2]) - float(bbox[0])
                bh = float(bbox[3]) - float(bbox[1])
                if bw > 1.0 and bh > 1.0:
                    aspect = max(bw / bh, bh / bw)
                    if aspect > max_cube_aspect_ratio:
                        continue
            if apparent_size_m is not None and math.isfinite(float(apparent_size_m)):
                if float(apparent_size_m) > max_cube_apparent_size_m:
                    continue

        out.append(
            {
                "class_name": cls_name,
                "confidence": round(float(getattr(item, "confidence", 0.0)), 4),
                "body_x": round(float(bx), 4),
                "body_y": round(float(by), 4),
                "body_z": round(float(bz), 4),
                "bearing_deg": round(float(bearing), 3),
                "depth_m": round(float(depth_m), 4),
                "mask_pixels": int(getattr(item, "mask_pixels", 0)),
                "bbox_xyxy": [int(v) for v in bbox] if bbox is not None else [0, 0, 0, 0],
                "depth_verified": depth_verified,
            }
        )
    out.sort(key=lambda t: (t["body_x"], -t["confidence"]))
    return out


class BodyTargetTracker:
    """机体坐标系轻量多帧时序跟踪器：远距弱目标双帧确认 + EMA 坐标防抖 + 单帧反光防闪断。"""

    def __init__(
        self,
        *,
        high_conf: float = 0.50,
        far_low_conf: float = 0.32,
        far_min_body_x_m: float = 1.20,
        match_radius_m: float = 0.22,
        ema_alpha: float = 0.68,
        coast_max_age_s: float = 0.28,
        track_ttl_s: float = 1.20,
    ) -> None:
        self.high_conf = float(high_conf)
        self.far_low_conf = float(far_low_conf)
        self.far_min_body_x_m = float(far_min_body_x_m)
        self.match_radius_m = float(match_radius_m)
        self.ema_alpha = float(ema_alpha)
        self.coast_max_age_s = float(coast_max_age_s)
        self.track_ttl_s = float(track_ttl_s)
        self._tracks: list[dict[str, Any]] = []

    def update(self, raw_targets: list[dict[str, Any]], now_s: float) -> list[dict[str, Any]]:
        self._tracks = [tr for tr in self._tracks if (now_s - tr["last_seen_s"]) <= self.track_ttl_s]
        matched_track_ids: set[int] = set()
        emitted: list[dict[str, Any]] = []

        for cand in raw_targets:
            conf = float(cand["confidence"])
            bx = float(cand["body_x"])
            by = float(cand["body_y"])
            is_far_weak = (
                bx >= self.far_min_body_x_m
                and conf >= self.far_low_conf
                and bool(cand.get("depth_verified", True))
            )
            if conf < self.high_conf and not is_far_weak:
                continue

            best_idx: int | None = None
            best_dist = self.match_radius_m
            for idx, tr in enumerate(self._tracks):
                if idx in matched_track_ids or tr["class_name"] != cand["class_name"]:
                    continue
                d = math.hypot(bx - tr["body_x"], by - tr["body_y"])
                if d <= best_dist:
                    best_dist = d
                    best_idx = idx

            if best_idx is not None:
                tr = self._tracks[best_idx]
                matched_track_ids.add(best_idx)
                a = self.ema_alpha
                tr["body_x"] = a * bx + (1.0 - a) * tr["body_x"]
                tr["body_y"] = a * by + (1.0 - a) * tr["body_y"]
                tr["body_z"] = a * float(cand["body_z"]) + (1.0 - a) * tr["body_z"]
                tr["depth_m"] = a * float(cand["depth_m"]) + (1.0 - a) * tr["depth_m"]
                tr["bearing_deg"] = a * float(cand["bearing_deg"]) + (1.0 - a) * tr["bearing_deg"]
                tr["confidence"] = max(conf, 0.75 * conf + 0.25 * tr["confidence"])
                tr["mask_pixels"] = int(cand["mask_pixels"])
                tr["bbox_xyxy"] = list(cand["bbox_xyxy"])
                tr["hits"] += 1
                tr["coasted_frames"] = 0
                tr["last_seen_s"] = now_s
                if conf >= self.high_conf or tr["hits"] >= 2:
                    tr["confirmed"] = True
            else:
                confirmed_now = conf >= self.high_conf
                tr = {
                    "class_name": cand["class_name"],
                    "confidence": conf,
                    "body_x": bx,
                    "body_y": by,
                    "body_z": float(cand["body_z"]),
                    "bearing_deg": float(cand["bearing_deg"]),
                    "depth_m": float(cand["depth_m"]),
                    "mask_pixels": int(cand["mask_pixels"]),
                    "bbox_xyxy": list(cand["bbox_xyxy"]),
                    "hits": 1,
                    "coasted_frames": 0,
                    "confirmed": confirmed_now,
                    "last_seen_s": now_s,
                }
                self._tracks.append(tr)
                matched_track_ids.add(len(self._tracks) - 1)

            if tr["confirmed"]:
                emitted.append(self._export_track(tr))

        # 对已连续稳定命中 >=3 帧的目标提供最多 1 帧 (<=0.28s) 的反光防闪断保活
        for idx, tr in enumerate(self._tracks):
            if idx in matched_track_ids or not tr["confirmed"]:
                continue
            if tr["hits"] >= 3 and tr["coasted_frames"] == 0 and (now_s - tr["last_seen_s"]) <= self.coast_max_age_s:
                tr["coasted_frames"] += 1
                emitted.append(self._export_track(tr, coasted=True))

        emitted.sort(key=lambda t: (t["body_x"], -t["confidence"]))
        return emitted

    @staticmethod
    def _export_track(tr: dict[str, Any], *, coasted: bool = False) -> dict[str, Any]:
        item = {
            "class_name": tr["class_name"],
            "confidence": round(float(tr["confidence"]), 4),
            "body_x": round(float(tr["body_x"]), 4),
            "body_y": round(float(tr["body_y"]), 4),
            "body_z": round(float(tr["body_z"]), 4),
            "bearing_deg": round(float(tr["bearing_deg"]), 3),
            "depth_m": round(float(tr["depth_m"]), 4),
            "mask_pixels": int(tr["mask_pixels"]),
            "bbox_xyxy": list(tr["bbox_xyxy"]),
        }
        if coasted:
            item["coasted"] = True
        return item


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=REPO_ROOT / "vision" / "configs" / "runtime.yaml")
    parser.add_argument("--model", type=Path, default=None, help="主分割权重路径（默认自动优先加载统一真机权重）")
    parser.add_argument("--aux-zucchini-model", type=Path, default=AUX_ZUCCHINI_WEIGHTS, help="旧权重模式下的西葫芦盲区补充权重")
    parser.add_argument("--disable-temporal-tracker", action="store_true", help="禁用多帧时序跟踪与远距双阈值确认")
    parser.add_argument("--profile", choices=("dog", "arm"), default="dog")
    parser.add_argument("--rgbd-host", default=os.environ.get("GO2_RGBD_HOST", "192.168.123.117"))
    parser.add_argument("--rgbd-port", type=int, default=5601)
    parser.add_argument("--rgbd-timeout", type=float, default=5.0)
    parser.add_argument("--camera-forward-offset", type=float, default=0.179)
    parser.add_argument("--camera-lateral-offset", type=float, default=-0.009)
    parser.add_argument("--camera-height", type=float, default=0.399)
    parser.add_argument("--camera-pitch-down-deg", type=float, default=40.34)
    parser.add_argument("--state-file", type=Path, required=True, help="实时最新帧检测状态 JSON 路径")
    parser.add_argument("--ready-file", type=Path, default=None, help="模型预热完成并收到首帧后写入的就绪标记")
    parser.add_argument("--check-only", action="store_true", help="仅校验参数与依赖路径，不启动相机")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    primary_model = (args.model if args.model is not None else resolve_default_front_model()).resolve()
    if args.check_only:
        print(
            f"FRONT DETECTOR STREAM CHECK OK: config={args.config.is_file()} "
            f"model={primary_model.is_file()} ({primary_model.name}) host={args.rgbd_host}:{args.rgbd_port}",
            flush=True,
        )
        return 0 if (args.config.is_file() and primary_model.is_file()) else 2

    from vision.perception_runtime import PerceptionRuntime
    from integration.adapters import detection_summary

    stop_requested = False

    def _on_signal(_sig, _frame) -> None:
        nonlocal stop_requested
        stop_requested = True

    signal.signal(signal.SIGINT, _on_signal)
    signal.signal(signal.SIGTERM, _on_signal)

    runtime = PerceptionRuntime(args.config, args.profile, primary_model)
    base_high_conf = float(runtime.config["model"]["confidence"])
    tracker: BodyTargetTracker | None = None
    if not args.disable_temporal_tracker:
        # 放宽底层候选框至 0.32，由 BodyTargetTracker 严格把关（近距仍需 >=0.50，远距 >=1.2m 需双帧深度物理验证）
        runtime.config["model"]["confidence"] = min(base_high_conf, 0.32)
        tracker = BodyTargetTracker(high_conf=base_high_conf, far_low_conf=0.32)

    # 当主模型仍为旧纯合成 best.pt 时，自动挂载西葫芦专精权重补盲；若已切换为统一真机权重则无需双模型
    aux_zucchini_seg = None
    using_legacy = (primary_model.resolve() == LEGACY_FRONT_WEIGHTS.resolve())
    if (
        using_legacy
        and args.aux_zucchini_model is not None
        and args.aux_zucchini_model.is_file()
        and os.environ.get("GO2_DISABLE_AUX_ZUCCHINI", "0").strip() != "1"
    ):
        from vision.perception_runtime.segmenter import YoloSegmenter
        aux_zucchini_seg = YoloSegmenter(
            args.aux_zucchini_model.resolve(),
            runtime.config,
            runtime.root / ".runtime_cache" / "ultralytics",
        )

    # 预热 2 帧消除首帧 JIT 抖动
    t0 = time.monotonic()
    dummy_img = np.zeros((480, 640, 3), dtype=np.uint8)
    for _ in range(2):
        runtime.segmenter.predict(dummy_img)
        if aux_zucchini_seg is not None:
            aux_zucchini_seg.predict(dummy_img)
    print(
        f"FRONT OBJECT DETECTOR WARMUP OK ({time.monotonic() - t0:.2f}s) "
        f"model={primary_model.name} aux_zucchini={aux_zucchini_seg is not None} tracker={tracker is not None}",
        flush=True,
    )

    camera_mount = CameraMount(
        forward_offset_m=args.camera_forward_offset,
        lateral_offset_m=args.camera_lateral_offset,
        height_m=args.camera_height,
        pitch_down_deg=args.camera_pitch_down_deg,
    )
    camera = TcpRgbdSource(host=args.rgbd_host, port=args.rgbd_port, timeout_s=args.rgbd_timeout)
    dashboard = DashboardPublisher()
    allowed = set(MISSION_CLASSES)

    seq = 0
    ready_written = False
    try:
        while not stop_requested:
            try:
                camera.start()
                frame = camera.read()
            except Exception as err:
                atomic_write_json(
                    args.state_file,
                    {
                        "seq": seq,
                        "wall_s": time.time(),
                        "camera_ok": False,
                        "error": str(err),
                        "targets": [],
                    },
                )
                try:
                    camera.stop()
                except Exception:
                    pass
                time.sleep(0.4)
                continue

            inf_t0 = time.perf_counter()
            detections = runtime.process(frame.color_bgr, frame.aligned_depth_m, frame.intrinsics)
            has_strong_zucchini = any(
                d.accepted and d.class_name == "zucchini" and d.confidence >= base_high_conf
                for d in detections
            )
            if aux_zucchini_seg is not None and not has_strong_zucchini:
                aux_raw = [r for r in aux_zucchini_seg.predict(frame.color_bgr) if r.class_name == "zucchini"]
                if aux_raw:
                    detections = [d for d in detections if d.class_name != "zucchini"]
                    detections.extend(
                        runtime.depth_filter.measure(r, frame.aligned_depth_m, frame.intrinsics)
                        for r in aux_raw
                    )
            inf_s = time.perf_counter() - inf_t0
            raw_targets = extract_accepted_body_targets(
                detections,
                camera_mount,
                allowed_classes=allowed,
            )
            targets = tracker.update(raw_targets, time.monotonic()) if tracker is not None else raw_targets
            seq += 1
            payload = {
                "seq": seq,
                "wall_s": time.time(),
                "frame_ts_ms": float(getattr(frame, "timestamp_ms", 0.0)),
                "camera_ok": True,
                "targets": targets,
            }
            atomic_write_json(args.state_file, payload)
            if not ready_written and args.ready_file is not None:
                atomic_write_json(args.ready_file, {"ready": True, "wall_s": time.time(), "seq": seq})
                ready_written = True

            # 按 trash_collection_pipeline 标准格式推送检测到监看台 http://127.0.0.1:8765
            # 同步标明是否真正通过机体几何门禁，消除“监看台画绿框但控制流未收到”的信息差
            try:
                passed_keys = {
                    (str(t["class_name"]), tuple(int(v) for v in t["bbox_xyxy"]))
                    for t in raw_targets
                }
                dash_dets = []
                for det in detections:
                    item_dict = detection_summary(det)
                    box_list = list(det.bbox_xyxy)
                    item_dict["bbox_xyxy"] = box_list
                    key = (str(det.class_name), tuple(int(v) for v in box_list))
                    passed_body = key in passed_keys
                    item_dict["passed_body_filter"] = passed_body
                    if item_dict.get("accepted") and not passed_body:
                        item_dict["accepted"] = False
                        item_dict["rejection_reason"] = "body_geom_filtered"
                    dash_dets.append(item_dict)
                dashboard.publish(
                    {
                        "kind": "trash",
                        "frame_id": int(getattr(frame, "frame_id", seq)),
                        "camera_timestamp_ms": float(getattr(frame, "timestamp_ms", 0.0)),
                        "width": int(frame.color_bgr.shape[1]),
                        "height": int(frame.color_bgr.shape[0]),
                        "state": "search",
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

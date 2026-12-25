#!/usr/bin/env python3
"""在 RTX 5070 上微调统一三类真机分割模型，并在独立真机 Val 集上与两套旧模型同台对比评测。"""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import shutil
import time
from typing import Any

import numpy as np
import torch
from ultralytics import YOLO

VISION_ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = VISION_ROOT.parent


def evaluate_model_on_val(model_path: Path, data_yaml: Path, label: str, imgsz: int = 960) -> dict[str, Any]:
    model = YOLO(str(model_path))
    # 测单帧 GPU 推理延迟
    dummy = np.zeros((480, 640, 3), dtype=np.uint8)
    for _ in range(3):
        model.predict(dummy, imgsz=imgsz, verbose=False, retina_masks=True)
    if torch.cuda.is_available():
        torch.cuda.synchronize()
    t0 = time.perf_counter()
    n_runs = 12
    for _ in range(n_runs):
        model.predict(dummy, imgsz=imgsz, verbose=False, retina_masks=True)
    if torch.cuda.is_available():
        torch.cuda.synchronize()
    avg_ms = (time.perf_counter() - t0) * 1000.0 / n_runs

    metrics = model.val(
        data=str(data_yaml),
        split="val",
        imgsz=imgsz,
        batch=4,
        conf=0.25,
        iou=0.6,
        verbose=False,
        plots=False,
    )
    names = metrics.names
    per_class: dict[str, Any] = {}
    # metrics.seg has per-class ap50 and ap
    for idx, cls_name in names.items():
        if idx < len(metrics.seg.ap50):
            p_i, r_i, ap50_i, ap_i = metrics.seg.class_result(idx)
            per_class[cls_name] = {
                "mask_precision": round(float(p_i), 4),
                "mask_recall": round(float(r_i), 4),
                "mask_mAP50": round(float(ap50_i), 4),
                "mask_mAP50_95": round(float(ap_i), 4),
            }

    return {
        "label": label,
        "model_path": str(model_path),
        "imgsz": imgsz,
        "avg_inference_ms": round(avg_ms, 2),
        "overall_mask_precision": round(float(metrics.seg.mp), 4),
        "overall_mask_recall": round(float(metrics.seg.mr), 4),
        "overall_mask_mAP50": round(float(metrics.seg.map50), 4),
        "overall_mask_mAP50_95": round(float(metrics.seg.map), 4),
        "overall_box_mAP50": round(float(metrics.box.map50), 4),
        "per_class": per_class,
    }


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--data", type=Path, default=VISION_ROOT / "datasets" / "go2_real_3cls_seg" / "data.yaml")
    ap.add_argument("--base-weights", type=Path, default=VISION_ROOT / "weights" / "best.pt")
    ap.add_argument("--out-weights", type=Path, default=VISION_ROOT / "weights" / "go2_real_unified_yolo11m_seg.pt")
    ap.add_argument("--epochs", type=int, default=25)
    ap.add_argument("--batch", type=int, default=2)
    ap.add_argument("--imgsz", type=int, default=960)
    args = ap.parse_args()

    cache_dir = VISION_ROOT / ".runtime_cache" / "ultralytics"
    cache_dir.mkdir(parents=True, exist_ok=True)
    os.environ.setdefault("YOLO_CONFIG_DIR", str(cache_dir))
    os.environ.setdefault("PYTORCH_CUDA_ALLOC_CONF", "expandable_segments:True")
    os.chdir(cache_dir)

    if not args.data.is_file():
        raise FileNotFoundError(f"Dataset YAML missing: {args.data}")

    project_dir = args.data.parent / "runs"
    run_name = "unified_real_yolo11m_seg"
    if (project_dir / run_name).exists():
        shutil.rmtree(project_dir / run_name)

    print(f"[TRAIN] Starting unified 3-class YOLO11m-seg fine-tuning on {torch.cuda.get_device_name(0)}...", flush=True)
    t_start = time.monotonic()
    model = YOLO(str(args.base_weights))
    model.train(
        data=str(args.data),
        epochs=args.epochs,
        imgsz=args.imgsz,
        batch=args.batch,
        device=0 if torch.cuda.is_available() else "cpu",
        workers=2,
        project=str(project_dir),
        name=run_name,
        exist_ok=True,
        pretrained=True,
        optimizer="AdamW",
        lr0=0.0005,
        lrf=0.05,
        cos_lr=True,
        warmup_epochs=2.0,
        weight_decay=0.0005,
        # 针对 Go2 环视多角度、远近跨度及地板高光专门定制的数据增强
        degrees=30.0,
        translate=0.12,
        scale=0.60,
        flipud=0.25,
        fliplr=0.50,
        hsv_h=0.015,
        hsv_s=0.55,
        hsv_v=0.45,
        mosaic=1.0,
        mixup=0.05,
        close_mosaic=8,
        patience=10,
        amp=True,
        plots=True,
        verbose=True,
    )
    train_elapsed_s = round(time.monotonic() - t_start, 1)
    if torch.cuda.is_available():
        torch.cuda.empty_cache()

    best_trained = project_dir / run_name / "weights" / "best.pt"
    if not best_trained.is_file():
        raise RuntimeError(f"Expected trained checkpoint missing: {best_trained}")
    shutil.copy2(best_trained, args.out_weights)
    print(f"[TRAIN] Unified checkpoint saved to {args.out_weights} ({train_elapsed_s}s)", flush=True)

    # 三方独立真机 Val 集硬核同台盲测对比
    model_a = VISION_ROOT / "weights" / "best.pt"
    model_b = REPO_ROOT / "manipulation" / "runtime" / "perception_runtime_v1" / "weights" / "paper_objects_dev_best.pt"

    print("[EVAL] Running 3-way blind benchmark on held-out real Go2 validation sessions...", flush=True)
    eval_a = evaluate_model_on_val(model_a, args.data, "legacy_model_A_best_pt (mcislab_synthetic)", args.imgsz)
    eval_b = evaluate_model_on_val(model_b, args.data, "legacy_model_B_paper_objects_pt (zucchini_ft)", args.imgsz)
    eval_new = evaluate_model_on_val(args.out_weights, args.data, "NEW_go2_real_unified_yolo11m_seg", args.imgsz)

    report = {
        "train_elapsed_s": train_elapsed_s,
        "gpu": torch.cuda.get_device_name(0) if torch.cuda.is_available() else "CPU",
        "epochs": args.epochs,
        "imgsz": args.imgsz,
        "models": [eval_a, eval_b, eval_new],
    }
    out_report = args.data.parent / "benchmark_comparison.json"
    out_report.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(json.dumps(report, indent=2, ensure_ascii=False), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

#!/usr/bin/env python3
"""一键根据 physical_calibration.yaml 生成复合 URDF & MJCF 并执行 < 5mm 质心精度校验。"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

PKG_ROOT = Path(__file__).resolve().parents[1]
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

from go2_rl_lab.composite_builder import build_and_verify_composite_assets


def main() -> int:
    parser = argparse.ArgumentParser(description="生成 Go2 EDU + PiPER-L 复合 URDF/MJCF 并核验质心误差")
    parser.add_argument(
        "--config",
        type=Path,
        default=PKG_ROOT / "configs/physical_calibration.yaml",
        help="物理标定 YAML 路径",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=PKG_ROOT / "assets",
        help="复合模型输出目录",
    )
    parser.add_argument(
        "--tolerance-mm",
        type=float,
        default=5.0,
        help="质心 XY 允许最大误差（mm）",
    )
    parser.add_argument(
        "--require-operator-verified",
        action="store_true",
        help="要求 physical_calibration.yaml 中 operator_verified=true（正式训练前强制开启）",
    )
    args = parser.parse_args()

    manifest = build_and_verify_composite_assets(
        calibration_yaml=args.config,
        output_dir=args.output_dir,
        tolerance_mm=args.tolerance_mm,
    )
    print(json.dumps(manifest, ensure_ascii=False, indent=2))

    if args.require_operator_verified and not manifest["operator_verified"]:
        print("[FAIL] operator_verified 为 false：尚未填入实机称重与卷尺数据，拒绝放行正式训练！", file=sys.stderr)
        return 2
    if not manifest["cross_check"]["passed"]:
        print("[FAIL] 复合模型质量或质心误差超出门禁阈值！", file=sys.stderr)
        return 1

    print(
        f"[PASS] 复合 URDF & MJCF 生成并校验通过："
        f"M={manifest['urdf']['final_mass_kg']:.3f} kg, "
        f"URDF CoM={manifest['urdf']['final_com_m']} m, "
        f"MJCF CoM={manifest['mjcf']['final_com_m']} m, "
        f"最大 XY 误差={manifest['cross_check']['max_com_xy_error_mm']:.4f} mm (< {args.tolerance_mm} mm)"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

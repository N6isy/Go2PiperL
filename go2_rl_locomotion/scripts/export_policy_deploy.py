#!/usr/bin/env python3
"""将 RSL-RL 训练好的 checkpoint (.pt) 导出为板端 C++ 与 MuJoCo 通用部署包：policy.onnx + deploy.yaml。

包含自动数值等价性校验（PyTorch Actor 输出 vs ONNXRuntime 推理输出 max_abs_diff < 1e-5）。
"""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
import torch
import torch.nn as nn
import yaml

PKG_ROOT = Path(__file__).resolve().parents[1]
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

from go2_rl_lab.contract import ACTION_DIM, TOTAL_ACTOR_OBS_DIM, make_deploy_yaml_dict


def _extract_actor_mlp_from_checkpoint(ckpt_path: Path) -> nn.Sequential:
    ckpt = torch.load(str(ckpt_path), map_location="cpu", weights_only=False)

    # 兼容 rsl-rl 5.x (actor_state_dict -> mlp.0.weight) 与 rsl-rl 2.x/3.x (model_state_dict -> actor.0.weight)
    if "actor_state_dict" in ckpt and isinstance(ckpt["actor_state_dict"], dict):
        state = ckpt["actor_state_dict"]
        prefix = "mlp."
    else:
        state = ckpt.get("model_state_dict", ckpt)
        prefix = "actor."

    linear_indices = sorted(
        {
            int(k[len(prefix) :].split(".")[0])
            for k in state.keys()
            if k.startswith(prefix) and k.endswith(".weight") and state[k].ndim == 2
        }
    )
    if not linear_indices:
        raise RuntimeError(f"在 checkpoint {ckpt_path} 中未找到 {prefix}*.weight 权重 (keys={list(state.keys())[:10]})")

    layers: list[nn.Module] = []
    for pos, idx in enumerate(linear_indices):
        w = state[f"{prefix}{idx}.weight"].float()
        b = state[f"{prefix}{idx}.bias"].float()
        lin = nn.Linear(w.shape[1], w.shape[0])
        with torch.no_grad():
            lin.weight.copy_(w)
            lin.bias.copy_(b)
        layers.append(lin)
        if pos < len(linear_indices) - 1:
            layers.append(nn.ELU())

    model = nn.Sequential(*layers)
    model.eval()
    in_dim = layers[0].in_features
    out_dim = layers[-1].out_features
    if in_dim != TOTAL_ACTOR_OBS_DIM or out_dim != ACTION_DIM:
        raise ValueError(
            f"策略维度不符合 265->12 契约: 实际 {in_dim}->{out_dim} (期望 {TOTAL_ACTOR_OBS_DIM}->{ACTION_DIM})"
        )
    return model


def export_onnx_and_yaml(
    ckpt_path: Path,
    out_dir: Path,
    phase: int = 1,
    opset: int = 17,
) -> tuple[Path, Path]:
    actor = _extract_actor_mlp_from_checkpoint(ckpt_path)
    out_dir.mkdir(parents=True, exist_ok=True)
    onnx_path = out_dir / "policy.onnx"
    yaml_path = out_dir / "deploy.yaml"

    dummy = torch.zeros((1, TOTAL_ACTOR_OBS_DIM), dtype=torch.float32)
    torch.onnx.export(
        actor,
        dummy,
        str(onnx_path),
        export_params=True,
        opset_version=opset,
        do_constant_folding=True,
        input_names=["obs"],
        output_names=["action"],
    )

    # 使用 onnxruntime 严格验证数值等价性
    import onnxruntime as ort

    sess = ort.InferenceSession(str(onnx_path), providers=["CPUExecutionProvider"])
    rng = np.random.default_rng(1234)
    test_obs = rng.standard_normal((8, TOTAL_ACTOR_OBS_DIM)).astype(np.float32)
    with torch.no_grad():
        pt_out = actor(torch.from_numpy(test_obs)).numpy()
    ort_outs = [sess.run(["action"], {"obs": test_obs[i : i + 1]})[0] for i in range(len(test_obs))]
    ort_out = np.concatenate(ort_outs, axis=0)
    max_diff = float(np.max(np.abs(pt_out - ort_out)))
    if max_diff > 1e-5:
        raise RuntimeError(f"ONNX 导出数值偏差过大: max_abs_diff={max_diff:.6e}")

    onnx_sha = hashlib.sha256(onnx_path.read_bytes()).hexdigest()
    urdf_sha = ""
    manifest_path = PKG_ROOT / "assets/composite_model_manifest.json"
    if manifest_path.is_file():
        urdf_sha = json.loads(manifest_path.read_text(encoding="utf-8")).get("urdf", {}).get("urdf_sha256", "")

    deploy_cfg = make_deploy_yaml_dict(
        phase=phase,
        onnx_filename=onnx_path.name,
        policy_sha256=onnx_sha,
        composite_urdf_sha256=urdf_sha,
    )
    yaml_path.write_text(yaml.safe_dump(deploy_cfg, allow_unicode=True, sort_keys=False), encoding="utf-8")
    print(f"[PASS] 导出完成: {onnx_path} (sha256={onnx_sha[:12]}...), PyTorch vs ONNX max_diff={max_diff:.3e}")
    print(f"[PASS] 部署配置: {yaml_path}")
    return onnx_path, yaml_path


def main() -> int:
    parser = argparse.ArgumentParser(description="导出 policy.onnx 与 deploy.yaml 并做 ONNXRuntime 校验")
    parser.add_argument("--checkpoint", type=Path, required=True, help="RSL-RL model_*.pt 路径")
    parser.add_argument("--output-dir", type=Path, required=True, help="输出目录")
    parser.add_argument("--phase", type=int, choices=(1, 2), default=1)
    args = parser.parse_args()

    export_onnx_and_yaml(args.checkpoint.expanduser().resolve(), args.output_dir.expanduser().resolve(), phase=args.phase)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

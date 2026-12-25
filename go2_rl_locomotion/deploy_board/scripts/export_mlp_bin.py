#!/usr/bin/env python3
import hashlib, shutil, struct, sys
from pathlib import Path
import numpy as np
import onnx
from onnx import numpy_helper
import onnxruntime as ort

exp_dir = Path(sys.argv[1]).resolve()
out_dir = Path(sys.argv[2]).resolve()
out_dir.mkdir(parents=True, exist_ok=True)

onnx_path = exp_dir / "policy.onnx"
yaml_path = exp_dir / "deploy.yaml"
model = onnx.load(str(onnx_path))
inits = {t.name: numpy_helper.to_array(t).astype(np.float32) for t in model.graph.initializer}

layers = []
nodes = list(model.graph.node)
i = 0
while i < len(nodes):
    n = nodes[i]
    assert n.op_type == "Gemm", f"Unexpected op: {n.op_type}"
    W = np.ascontiguousarray(inits[n.input[1]], dtype=np.float32)
    b = np.ascontiguousarray(inits[n.input[2]], dtype=np.float32)
    act = 0
    if i + 1 < len(nodes) and nodes[i + 1].op_type == "Elu":
        act = 1
        i += 2
    else:
        i += 1
    layers.append((W, b, act))

bin_path = out_dir / "policy_mlp.bin"
with open(bin_path, "wb") as f:
    f.write(b"G2RL")
    f.write(struct.pack("<II", 1, len(layers)))
    for W, b, act in layers:
        out_dim, in_dim = W.shape
        assert b.shape == (out_dim,)
        f.write(struct.pack("<III", out_dim, in_dim, act))
        f.write(W.tobytes())
        f.write(b.tobytes())

# 生成 16 组随机输入 + onnxruntime 黄金真值用于板端 C++ 比特级校验
sess = ort.InferenceSession(str(onnx_path), providers=["CPUExecutionProvider"])
rng = np.random.default_rng(20261218)
in_dim0 = layers[0][0].shape[1]
out_dimN = layers[-1][0].shape[0]
xs = rng.uniform(-3.0, 3.0, size=(16, in_dim0)).astype(np.float32)
ys = np.vstack([sess.run(["action"], {"obs": xs[k:k+1]})[0] for k in range(16)]).astype(np.float32)
with open(out_dir / "parity_vectors.bin", "wb") as f:
    f.write(struct.pack("<III", 16, in_dim0, out_dimN))
    f.write(xs.tobytes())
    f.write(ys.tobytes())

shutil.copy2(yaml_path, out_dir / "deploy.yaml")
sha = hashlib.sha256(bin_path.read_bytes()).hexdigest()[:16]
print(f"[EXPORT OK] layers={len(layers)} in={in_dim0} out={out_dimN} bin_sha={sha} size={bin_path.stat().st_size}B")

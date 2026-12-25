#!/usr/bin/env python3
import hashlib, struct, sys
from pathlib import Path
import numpy as np
import onnx
from onnx import numpy_helper
import onnxruntime as ort

exp_dir = Path(sys.argv[1])
out_dir = Path(sys.argv[2])
out_dir.mkdir(parents=True, exist_ok=True)

onnx_path = exp_dir / "policy.onnx"
m = onnx.load(str(onnx_path))
inits = {t.name: numpy_helper.to_array(t).astype(np.float32) for t in m.graph.initializer}

layers = []
for node in m.graph.node:
    if node.op_type == "Gemm":
        w = inits[node.input[1]]
        b = inits[node.input[2]]
        layers.append((w, b))
assert len(layers) == 4, f"Expected 4 Gemm layers, got {len(layers)}"

bin_path = out_dir / "policy.mlp.bin"
with open(bin_path, "wb") as f:
    f.write(b"G2ML")
    f.write(struct.pack("<II", 1, len(layers)))
    for w, b in layers:
        assert w.ndim == 2 and b.ndim == 1 and w.shape[0] == b.shape[0]
        f.write(struct.pack("<II", w.shape[0], w.shape[1]))
        f.write(np.ascontiguousarray(w, dtype="<f4").tobytes())
        f.write(np.ascontiguousarray(b, dtype="<f4").tobytes())

sess = ort.InferenceSession(str(onnx_path), providers=["CPUExecutionProvider"])
rng = np.random.default_rng(20261218)
xs = rng.normal(0.0, 1.2, size=(10, layers[0][0].shape[1])).astype(np.float32)
ys = np.vstack([sess.run(["action"], {"obs": xs[i:i+1]})[0][0] for i in range(10)]).astype(np.float32)

vec_path = out_dir / "verify_vectors.bin"
with open(vec_path, "wb") as f:
    f.write(b"G2VT")
    f.write(struct.pack("<III", xs.shape[0], xs.shape[1], ys.shape[1]))
    f.write(np.ascontiguousarray(xs, dtype="<f4").tobytes())
    f.write(np.ascontiguousarray(ys, dtype="<f4").tobytes())

(out_dir / "deploy.yaml").write_bytes((exp_dir / "deploy.yaml").read_bytes())
sha = hashlib.sha256(bin_path.read_bytes()).hexdigest()[:16]
print(f"Exported {bin_path} ({bin_path.stat().st_size} B, sha256={sha}...) + {vec_path}")

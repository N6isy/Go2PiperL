#!/usr/bin/env bash
set -euo pipefail
DEPLOY_ROOT="$(cd "$(dirname "$0")/.." && pwd)"
EXP_DIR="${1:-/home/liuzeqi/EAI/main/Go2_Codebase/go2_rl_locomotion/exported/phase1_v19_trot2hz_clock}"
SDK_ROOT="/home/liuzeqi/unitree_sdk2"
BOARD="lzq@192.168.123.117"
REMOTE="/home/lzq/Project/go2_rl_deploy"
ISAAC_PY="/home/liuzeqi/miniconda3/envs/isaaclab/bin/python"

echo "=== [1/4] 从 ONNX 导出零依赖 MLP 权重与 10 组黄金校验向量 ==="
"$ISAAC_PY" "$DEPLOY_ROOT/scripts/export_mlp_bin.py" "$EXP_DIR" "$DEPLOY_ROOT/model"

echo "=== [2/4] 同步源码、模型与独立 unitree_sdk2(aarch64) 到板端 $REMOTE ==="
ssh "$BOARD" "mkdir -p $REMOTE/{cpp/src,config,scripts,model,logs,build,third_party/lib}"
rsync -av --delete "$DEPLOY_ROOT/cpp/" "$BOARD:$REMOTE/cpp/"
rsync -av "$DEPLOY_ROOT/config/" "$BOARD:$REMOTE/config/"
rsync -av "$DEPLOY_ROOT/scripts/" "$BOARD:$REMOTE/scripts/"
rsync -av "$DEPLOY_ROOT/model/" "$BOARD:$REMOTE/model/"
rsync -a "$SDK_ROOT/include/" "$BOARD:$REMOTE/third_party/include/"
rsync -a "$SDK_ROOT/thirdparty/include/" "$BOARD:$REMOTE/third_party/thirdparty_include/"
rsync -a "$SDK_ROOT/lib/aarch64/libunitree_sdk2.a" \
         "$SDK_ROOT/thirdparty/lib/aarch64/libddsc.so"* \
         "$SDK_ROOT/thirdparty/lib/aarch64/libddscxx.so"* \
         "$BOARD:$REMOTE/third_party/lib/"

echo "=== [3/4] 在 Orin NX 板端干净全量编译 C++17 (-j2，规避板端无RTC时钟偏差) ==="
ssh "$BOARD" "find $REMOTE/cpp -type f -exec touch {} + && cd $REMOTE/build && rm -rf * && cmake ../cpp && make -j2"

echo "=== [4/4] 板端开机零风险数值自检 (Eigen3 vs ONNX < 1e-4) ==="
ssh "$BOARD" "cd $REMOTE && LD_LIBRARY_PATH=$REMOTE/third_party/lib ./build/go2_rl_ctrl --verify-only --config model/deploy.yaml --model model/policy.mlp.bin --verify model/verify_vectors.bin"

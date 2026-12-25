#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT"
export LD_LIBRARY_PATH="$ROOT/third_party/lib:${LD_LIBRARY_PATH:-}"
export CYCLONEDDS_URI="file://$ROOT/config/cyclonedds_go2_wired.xml"
exec taskset -c 2 "$ROOT/build/go2_rl_ctrl" --iface eth0 --dry-run \
  --config "$ROOT/model/deploy.yaml" --model "$ROOT/model/policy.mlp.bin" \
  --verify "$ROOT/model/verify_vectors.bin" --log-dir "$ROOT/logs" "$@"

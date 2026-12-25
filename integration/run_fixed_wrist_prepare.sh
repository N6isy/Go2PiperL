#!/usr/bin/env bash
# Board address and transport are configured in run_fixed_wrist_demo.sh.
# Default: plan only. Explicit execution uses FIXED_WRIST_EMPTY_DEMO confirmation.
set -eo pipefail
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec bash "$SCRIPT_DIR/run_fixed_wrist_demo.sh" --prepare-only "$@"

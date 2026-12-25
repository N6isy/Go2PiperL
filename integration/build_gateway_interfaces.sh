#!/usr/bin/env bash
set -euo pipefail

# Build only the shared D1 ROS messages/actions needed by the host-side Go2
# gateway.  Do not reuse manipulation/install: that overlay is built inside
# the /workspace container and its symlinks are intentionally container-local.
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
ROS_SETUP="/opt/ros/humble/setup.bash"

if [[ ! -f "$ROS_SETUP" ]]; then
  echo "ROS 2 Humble setup not found: $ROS_SETUP" >&2
  exit 2
fi
# shellcheck disable=SC1091
set +u
source "$ROS_SETUP"
set -u

colcon --log-base "$SCRIPT_DIR/log/d1_gateway_interfaces" build \
  --base-paths "$REPO_ROOT/manipulation/src" \
  --packages-select d1_interfaces \
  --build-base "$SCRIPT_DIR/build/d1_gateway_interfaces" \
  --install-base "$SCRIPT_DIR/install/d1_gateway_interfaces" \
  --event-handlers console_direct+

echo "D1 gateway interfaces ready: $SCRIPT_DIR/install/d1_gateway_interfaces/setup.bash"

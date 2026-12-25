#!/usr/bin/env bash
set -euo pipefail
# ------------------------------ User settings ------------------------------
IMAGE="unitree-d1-manipulation:arm64"
CONTAINER="unitree-d1-manipulation-arm64"
RECEIVE_MAX_BYTES="16777216"
SEND_MAX_BYTES="16777216"
# ---------------------------------------------------------------------------
keys=(net.core.rmem_max net.core.wmem_max)
case "$*" in
  --check)
    sysctl "${keys[@]}"
    exit 0
    ;;
  '--apply --confirm DDS_BUFFER_TUNE') ;;
  *)
    echo "Usage: $0 --check | --apply --confirm DDS_BUFFER_TUNE" >&2
    exit 2
    ;;
esac
echo "Before (save these values for rollback):"
sysctl "${keys[@]}"
# Never lower a previously configured limit. Defaults are unchanged, so
# unrelated applications do not suddenly acquire larger default queues.
receive=$(sysctl -n net.core.rmem_max)
send=$(sysctl -n net.core.wmem_max)
(( receive >= RECEIVE_MAX_BYTES )) || receive="$RECEIVE_MAX_BYTES"
(( send >= SEND_MAX_BYTES )) || send="$SEND_MAX_BYTES"
if docker inspect --format '{{.HostConfig.NetworkMode}} {{.HostConfig.Privileged}} {{.State.Running}}' "$CONTAINER" 2>/dev/null | grep -Fx 'host true true' >/dev/null; then
  docker exec --user 0 "$CONTAINER" sysctl -w "net.core.rmem_max=$receive" "net.core.wmem_max=$send"
else
  # A one-shot host-network helper has no ROS entrypoint, no devices, and no
  # command publisher. It changes only the two explicitly named runtime limits.
  docker run --rm --network host --privileged --entrypoint sysctl "$IMAGE" \
    -w "net.core.rmem_max=$receive" "net.core.wmem_max=$send"
fi
echo "Runtime limits applied; reboot resets them unless your OS already persists them."
echo "Restart D1 only after the physical arm safety checklist; existing sockets are unchanged."

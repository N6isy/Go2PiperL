#!/usr/bin/env bash
set -euo pipefail

# Run one physical pickup/return/drop/patrol-watch cycle at a time.  A failed
# cycle stops the loop; it is never retried automatically with ambiguous state.
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [[ "${1:-}" != "--execute" || "${2:-}" != "--confirm" || \
      "${3:-}" != "SUPERVISED_MVP_REPEAT" || "${4:-}" != "--max-cycles" || \
      $# -ne 5 || ! "${5:-}" =~ ^[0-9]+$ ]]; then
  echo "Usage: $0 --execute --confirm SUPERVISED_MVP_REPEAT --max-cycles N" >&2
  echo "N=0 repeats until Ctrl+C; use N=1 for the first supervised full-cycle acceptance." >&2
  exit 2
fi

maximum_cycles=$5
cycle=0
child_pid=""
cleaning=false

cleanup() {
  local status=$?
  [[ "$cleaning" == false ]] || exit "$status"
  cleaning=true
  trap - EXIT INT TERM
  if [[ -n "$child_pid" ]]; then
    kill -INT -- "-$child_pid" 2>/dev/null || true
    wait "$child_pid" 2>/dev/null || true
  fi
  exit "$status"
}
trap cleanup EXIT INT TERM

while [[ "$maximum_cycles" -eq 0 || "$cycle" -lt "$maximum_cycles" ]]; do
  cycle=$((cycle + 1))
  if [[ "$maximum_cycles" -eq 0 || "$cycle" -lt "$maximum_cycles" ]]; then
    echo "MVP PHYSICAL CYCLE $cycle: pick attempt, basket return/drop, then walking patrol until the next verified yellow cube."
  else
    echo "MVP PHYSICAL CYCLE $cycle: pick attempt, basket return/drop, then return to patrol entry and stop."
  fi
  cycle_args=(--execute-mvp-cycle --confirm SUPERVISED_MVP_CYCLE)
  if [[ "$maximum_cycles" -eq 0 || "$cycle" -lt "$maximum_cycles" ]]; then
    cycle_args+=(--watch-next-target)
  fi
  setsid "$SCRIPT_DIR/run_integrated_real_task.sh" \
    "${cycle_args[@]}" &
  child_pid=$!
  set +e
  wait "$child_pid"
  child_status=$?
  set -e
  child_pid=""
  if [[ "$child_status" -ne 0 ]]; then
    echo "MVP cycle $cycle stopped with status $child_status; no automatic retry." >&2
    exit "$child_status"
  fi
  echo "MVP cycle $cycle completed; ready for the next supervised stage."
done

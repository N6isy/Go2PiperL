#!/usr/bin/env bash
set -euo pipefail

# Run on the Go2 Orin. This keeps the D1 stack and front RGB-D streamer
# detached from operator terminals while preserving explicit safe start/stop.
PROJECT_ROOT="${GO2_PROJECT_ROOT:-/home/lzq/Project/Go2_Codebase}"
D1_DIR="$PROJECT_ROOT/manipulation"
STREAMER_DIR="${GO2_RGBD_BRIDGE_DIR:-/home/lzq/go2_rgbd_bridge/orin}"
STATE_DIR="${GO2_SERVICE_STATE_DIR:-/tmp/go2_d1_integrated_services}"
D1_PID_FILE="$STATE_DIR/d1.pid"
STREAM_PID_FILE="$STATE_DIR/front_rgbd.pid"
D1_LOG="$STATE_DIR/d1.log"
STREAM_LOG="$STATE_DIR/front_rgbd.log"

mkdir -p "$STATE_DIR"

usage() {
  cat <<'EOF'
Usage:
  ./manage_go2_board_services.sh start --confirm REAL_ROBOT_READY [--d1-only]
  ./manage_go2_board_services.sh start-camera --confirm CAMERA_ONLY
  ./manage_go2_board_services.sh status
  ./manage_go2_board_services.sh task-status
  ./manage_go2_board_services.sh recover-stowed --confirm STOWED_MOVE
  ./manage_go2_board_services.sh logs
  ./manage_go2_board_services.sh stop-streamer
  ./manage_go2_board_services.sh stop --confirm SAFE_TO_STOP_D1

start launches D1 first and waits for its task Actions. --d1-only keeps the
front RGB-D streamer stopped for a direct lying-arm pick. stop always stops
the streamer before D1. start-camera starts only the explicitly selected
front camera and never starts D1 or publishes a robot command.
EOF
}

docker_ros() {
  docker exec unitree-d1-manipulation-arm64 \
    /usr/local/bin/d1-docker-entrypoint bash -lc \
    'set +u; source /opt/ros/humble/setup.bash; source /workspace/install/setup.bash; set -u; export ROS_DOMAIN_ID=0; exec "$@"' \
    d1-board-command "$@"
}

task_status() {
  docker_ros timeout 10 ros2 topic echo /arm/task_status --once \
    --qos-reliability reliable \
    --qos-durability transient_local
}

task_ready() {
  local output=$1
  grep -qE '^state:[[:space:]]*1$' <<<"$output" &&
    grep -qE '^payload_state:[[:space:]]*0$' <<<"$output" &&
    grep -qE '^canonical_pose:[[:space:]]*0$' <<<"$output"
}

report_joint_feedback_contract() {
  local isolated_type
  isolated_type=$(docker_ros timeout 5 ros2 topic type /d1/joint_states 2>/dev/null || true)
  if grep -q 'sensor_msgs/msg/JointState' <<<"$isolated_type"; then
    echo "D1 JOINT FEEDBACK READY: /d1/joint_states"
  else
    echo "WARNING: this running D1 process does not publish /d1/joint_states." >&2
    echo "The local Go2 gateway can read legacy /joint_states through an exact Joint0..Joint5 filter," >&2
    echo "but before a real grasp, safely stop and restart D1 so MoveIt also uses the isolated topic." >&2
  fi
}

read_pid() {
  local file=$1
  [[ -r "$file" ]] || return 1
  local pid
  pid=$(<"$file")
  [[ "$pid" =~ ^[0-9]+$ ]] || return 1
  printf '%s\n' "$pid"
}

group_alive() {
  local pid=$1
  kill -0 -- "-$pid" 2>/dev/null
}

stop_group() {
  local name=$1
  local pid_file=$2
  local pid
  pid=$(read_pid "$pid_file" 2>/dev/null || true)
  if [[ -z "$pid" ]] || ! group_alive "$pid"; then
    rm -f "$pid_file"
    printf '%s: not running\n' "$name"
    return 0
  fi
  printf 'Stopping %s process group %s...\n' "$name" "$pid"
  kill -INT -- "-$pid" 2>/dev/null || true
  for _ in $(seq 1 150); do
    group_alive "$pid" || break
    sleep 0.1
  done
  if group_alive "$pid"; then
    kill -TERM -- "-$pid" 2>/dev/null || true
    for _ in $(seq 1 50); do
      group_alive "$pid" || break
      sleep 0.1
    done
  fi
  rm -f "$pid_file"
}

status_one() {
  local name=$1
  local pid_file=$2
  local log_file=$3
  local pid
  pid=$(read_pid "$pid_file" 2>/dev/null || true)
  if [[ -n "$pid" ]] && group_alive "$pid"; then
    printf '%-14s RUNNING pid=%s log=%s\n' "$name" "$pid" "$log_file"
  else
    printf '%-14s STOPPED log=%s\n' "$name" "$log_file"
  fi
}

front_streamer_listener_pid() {
  # ss reports the real owner even when an earlier manual streamer was not
  # launched by this manager and therefore has no managed pid file.
  ss -H -ltnp 'sport = :5601' 2>/dev/null | \
    sed -nE 's/.*pid=([0-9]+).*/\1/p' | head -n 1
}

release_stale_front_streamer_port() {
  local listener_pid expected_exe actual_exe command
  listener_pid=$(front_streamer_listener_pid || true)
  [[ -z "$listener_pid" ]] && return 0

  expected_exe=$(readlink -f "$STREAMER_DIR/go2_orin_rgbd_streamer" 2>/dev/null || true)
  actual_exe=$(readlink -f "/proc/$listener_pid/exe" 2>/dev/null || true)
  command=$(tr '\0' ' ' <"/proc/$listener_pid/cmdline" 2>/dev/null || true)
  if [[ -z "$expected_exe" || "$actual_exe" != "$expected_exe" ]]; then
    echo "TCP 5601 is occupied by an unmanaged process (pid=$listener_pid): $command" >&2
    echo "Refusing to stop an unknown process. Inspect it before retrying." >&2
    return 1
  fi

  echo "Stopping stale unmanaged front RGB-D streamer on TCP 5601 (pid=$listener_pid)..."
  if kill -0 -- "-$listener_pid" 2>/dev/null; then
    kill -INT -- "-$listener_pid" 2>/dev/null || true
  else
    kill -INT "$listener_pid" 2>/dev/null || true
  fi
  for _ in $(seq 1 30); do
    [[ "$(front_streamer_listener_pid || true)" != "$listener_pid" ]] && return 0
    sleep 0.1
  done

  # The streamer occasionally remains blocked in a camera read after SIGINT.
  # It has already been verified above as this project's exact executable, so
  # SIGTERM is a safe, narrowly-scoped cleanup fallback.
  echo "Stale front RGB-D streamer ignored SIGINT; sending SIGTERM to the verified streamer..."
  if kill -0 -- "-$listener_pid" 2>/dev/null; then
    kill -TERM -- "-$listener_pid" 2>/dev/null || true
  else
    kill -TERM "$listener_pid" 2>/dev/null || true
  fi
  for _ in $(seq 1 20); do
    [[ "$(front_streamer_listener_pid || true)" != "$listener_pid" ]] && return 0
    sleep 0.1
  done

  # This is deliberately a last resort: the target was proven above to be
  # exactly go2_orin_rgbd_streamer and owns only the front-camera TCP stream.
  # SIGKILL is required for old builds which catch SIGTERM while blocked in a
  # RealSense call.  It never targets an unknown process or a D1/Go2 controller.
  echo "Stale front RGB-D streamer ignored SIGTERM; force-stopping the verified streamer..."
  if kill -0 -- "-$listener_pid" 2>/dev/null; then
    kill -KILL -- "-$listener_pid" 2>/dev/null || true
  else
    kill -KILL "$listener_pid" 2>/dev/null || true
  fi
  for _ in $(seq 1 20); do
    [[ "$(front_streamer_listener_pid || true)" != "$listener_pid" ]] && return 0
    sleep 0.1
  done
  echo "Stale front RGB-D streamer did not release TCP 5601 after SIGINT/SIGTERM/SIGKILL; no replacement was started." >&2
  return 1
}

start_services() {
  [[ "${1:-}" == "--confirm" && "${2:-}" == "REAL_ROBOT_READY" ]] || {
    echo "Refusing start: use --confirm REAL_ROBOT_READY after the physical checklist." >&2
    exit 2
  }
  local d1_only=false
  if [[ "${3:-}" == "--d1-only" ]]; then
    d1_only=true
  elif [[ -n "${3:-}" ]]; then
    echo "Unknown start option: ${3}" >&2
    exit 2
  fi
  [[ -z "${4:-}" ]] || { echo "Unexpected start arguments" >&2; exit 2; }
  [[ -x "$D1_DIR/deploy/start_d1_manipulation.sh" ]] || {
    echo "D1 launcher is missing: $D1_DIR/deploy/start_d1_manipulation.sh" >&2
    exit 2
  }
  [[ -x "$STREAMER_DIR/run_rgbd_streamer.sh" ]] || {
    echo "Front RGB-D launcher is missing: $STREAMER_DIR/run_rgbd_streamer.sh" >&2
    exit 2
  }
  local existing d1_pid
  existing=$(read_pid "$D1_PID_FILE" 2>/dev/null || true)
  if [[ -n "$existing" ]] && group_alive "$existing"; then
    d1_pid=$existing
    printf 'Reusing managed D1 service: pid=%s log=%s\n' "$d1_pid" "$D1_LOG"
  else
    rm -f "$D1_PID_FILE"
    if docker container inspect unitree-d1-manipulation-arm64 >/dev/null 2>&1; then
      echo "D1 container already exists but is not owned by this manager; use status/logs and stop the legacy stack safely." >&2
      exit 3
    fi

    : >"$D1_LOG"
    nohup setsid "$D1_DIR/deploy/start_d1_manipulation.sh" >"$D1_LOG" 2>&1 </dev/null &
    d1_pid=$!
    printf '%s\n' "$d1_pid" >"$D1_PID_FILE"
    printf 'D1 starting: pid=%s log=%s\n' "$d1_pid" "$D1_LOG"

    local ready=false
    for _ in $(seq 1 180); do
      if grep -q "pick_object and drop_object are ready to accept commands" "$D1_LOG"; then
        ready=true
        break
      fi
      if grep -qE "PREFLIGHT FAILED|ERROR: container|process has died" "$D1_LOG" || ! group_alive "$d1_pid"; then
        echo "D1 failed before readiness. Recent log:" >&2
        tail -n 80 "$D1_LOG" >&2
        echo "No automatic D1 stop was issued; inspect the physical arm and service state." >&2
        exit 4
      fi
      sleep 1
    done
    if [[ "$ready" != true ]]; then
      echo "D1 readiness timed out after 180 seconds." >&2
      tail -n 80 "$D1_LOG" >&2
      echo "No automatic D1 stop was issued; inspect the physical arm and service state." >&2
      exit 4
    fi
  fi

  # Action availability alone is insufficient for motion handoff.  The task
  # manager must also report READY_STOWED / EMPTY / STOWED.  If it does not,
  # leave D1 alive so the operator can inspect or explicitly recover it.
  local status_output=""
  for _ in $(seq 1 6); do
    status_output=$(task_status 2>&1 || true)
    task_ready "$status_output" && break
    sleep 1
  done
  if ! task_ready "$status_output"; then
    echo "D1 Actions are up, but the arm is not READY_STOWED / EMPTY / STOWED:" >&2
    echo "$status_output" >&2
    echo "D1 remains running. After the physical safety checklist, run:" >&2
    echo "  $0 recover-stowed --confirm STOWED_MOVE" >&2
    exit 6
  fi
  report_joint_feedback_contract

  if [[ "$d1_only" == true ]]; then
    stop_group FRONT_RGBD "$STREAM_PID_FILE"
    printf 'D1-ONLY SERVICE READY: D1 pid=%s; front RGB-D is stopped\n' "$d1_pid"
    return 0
  fi

  # D1 has already claimed wrist serial 233622079350. The bridge can now open
  # the remaining front camera without racing the wrist driver.
  local stream_pid
  stream_pid=$(read_pid "$STREAM_PID_FILE" 2>/dev/null || true)
  if [[ -n "$stream_pid" ]] && group_alive "$stream_pid"; then
    printf 'Reusing managed front RGB-D streamer: pid=%s log=%s\n' "$stream_pid" "$STREAM_LOG"
  else
    rm -f "$STREAM_PID_FILE"
    release_stale_front_streamer_port
    : >"$STREAM_LOG"
    nohup setsid "$STREAMER_DIR/run_rgbd_streamer.sh" >"$STREAM_LOG" 2>&1 </dev/null &
    local stream_launcher_pid=$!
    local listener_pid=""
    local stream_ready=false
    # util-linux setsid may fork when invoked from a process-group leader, so
    # $! can be a short-lived launcher rather than the actual streamer. Track
    # the confirmed TCP listener PID instead; it is also its own process-group
    # leader and therefore works with status/stop_group.
    for _ in $(seq 1 50); do
      listener_pid=$(front_streamer_listener_pid || true)
      if [[ -n "$listener_pid" ]]; then
        stream_pid=$listener_pid
        stream_ready=true
        break
      fi
      sleep 0.1
    done
    if [[ "$stream_ready" != true ]]; then
      echo "Front RGB-D streamer exited during startup. Recent log:" >&2
      tail -n 80 "$STREAM_LOG" >&2
      exit 5
    fi
    printf '%s\n' "$stream_pid" >"$STREAM_PID_FILE"
    # Keep the local variable referenced so shellcheck-style linters do not
    # mistake the detached launch for an accidental background command.
    : "$stream_launcher_pid"
  fi
  printf 'BOARD SERVICES READY: D1 pid=%s, front RGB-D pid=%s\n' "$d1_pid" "$stream_pid"
}

start_camera_only() {
  [[ "${1:-}" == "--confirm" && "${2:-}" == "CAMERA_ONLY" ]] || {
    echo "Refusing camera start: use --confirm CAMERA_ONLY." >&2
    exit 2
  }
  [[ -z "${3:-}" ]] || { echo "Unexpected camera arguments" >&2; exit 2; }
  [[ -x "$STREAMER_DIR/run_rgbd_streamer.sh" ]] || {
    echo "Front RGB-D launcher is missing: $STREAMER_DIR/run_rgbd_streamer.sh" >&2
    exit 2
  }
  local stream_pid
  stream_pid=$(read_pid "$STREAM_PID_FILE" 2>/dev/null || true)
  if [[ -n "$stream_pid" ]] && group_alive "$stream_pid"; then
    printf 'Reusing managed front RGB-D streamer: pid=%s log=%s\n' "$stream_pid" "$STREAM_LOG"
    return 0
  fi
  rm -f "$STREAM_PID_FILE"
  release_stale_front_streamer_port
  : >"$STREAM_LOG"
  nohup setsid "$STREAMER_DIR/run_rgbd_streamer.sh" >"$STREAM_LOG" 2>&1 </dev/null &
  local stream_launcher_pid=$!
  local listener_pid=""
  for _ in $(seq 1 50); do
    listener_pid=$(front_streamer_listener_pid || true)
    if [[ -n "$listener_pid" ]]; then
      printf '%s\n' "$listener_pid" >"$STREAM_PID_FILE"
      printf 'CAMERA-ONLY READY: front RGB-D pid=%s log=%s; D1 was not started\n' \
        "$listener_pid" "$STREAM_LOG"
      : "$stream_launcher_pid"
      return 0
    fi
    sleep 0.1
  done
  echo "Front RGB-D streamer exited during camera-only startup. Recent log:" >&2
  tail -n 80 "$STREAM_LOG" >&2
  exit 5
}

command=${1:-}
shift || true
case "$command" in
  start)
    start_services "$@"
    ;;
  start-camera)
    start_camera_only "$@"
    ;;
  status)
    status_one D1 "$D1_PID_FILE" "$D1_LOG"
    status_one FRONT_RGBD "$STREAM_PID_FILE" "$STREAM_LOG"
    docker ps --format '{{.Names}} {{.Status}}' | grep unitree-d1-manipulation || true
    ;;
  task-status)
    task_status
    ;;
  recover-stowed)
    [[ "${1:-}" == "--confirm" && "${2:-}" == "STOWED_MOVE" ]] || {
      echo "Refusing recovery: first support D1, clear the workspace, verify EMPTY, and keep the emergency stop ready." >&2
      echo "Then use: $0 recover-stowed --confirm STOWED_MOVE" >&2
      exit 2
    }
    docker_ros ros2 run d1_bringup recover_stowed --confirm STOWED_MOVE
    ;;
  logs)
    touch "$D1_LOG" "$STREAM_LOG"
    exec tail -n 80 -F "$D1_LOG" "$STREAM_LOG"
    ;;
  stop-streamer)
    stop_group FRONT_RGBD "$STREAM_PID_FILE"
    ;;
  stop)
    [[ "${1:-}" == "--confirm" && "${2:-}" == "SAFE_TO_STOP_D1" ]] || {
      echo "Refusing D1 stop: first verify READY_STOWED / EMPTY, then use --confirm SAFE_TO_STOP_D1." >&2
      exit 2
    }
    status_output=$(task_status 2>&1 || true)
    if ! task_ready "$status_output"; then
      echo "Refusing D1 stop because READY_STOWED / EMPTY / STOWED was not verified:" >&2
      echo "$status_output" >&2
      exit 7
    fi
    stop_group FRONT_RGBD "$STREAM_PID_FILE"
    stop_group D1 "$D1_PID_FILE"
    if docker container inspect unitree-d1-manipulation-arm64 >/dev/null 2>&1; then
      docker stop --time 15 unitree-d1-manipulation-arm64 >/dev/null
    fi
    ;;
  *)
    usage >&2
    exit 2
    ;;
esac

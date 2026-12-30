#!/usr/bin/env bash
# ==============================================================================
# Go2PiperL 开发机本地环境自动加载与网络自探测库（支持多人任意电脑开箱即用）
#
# 用法：在入口脚本中设置 REPO_ROOT 后执行：
#   source "$REPO_ROOT/scripts/load_local_env.sh"
#
# 优先级：当前 Shell 显式环境变量 > 仓库根目录 .env.local > 自动探测默认值
# ==============================================================================

_GO2_ENV_REPO_ROOT="${REPO_ROOT:-$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)}"

# 1. 加载本机私有覆盖配置（.env.local 已被 .gitignore 忽略，不覆盖调用方已显式传入的环境变量）
if [[ -f "$_GO2_ENV_REPO_ROOT/.env.local" ]]; then
  while IFS= read -r _line || [[ -n "$_line" ]]; do
    # 跳过空行与注释
    [[ -z "$_line" || "$_line" =~ ^[[:space:]]*# ]] && continue
    # 仅解析 KEY=VALUE 格式
    if [[ "$_line" =~ ^[[:space:]]*(export[[:space:]]+)?([A-Za-z_][A-Za-z0-9_]*)=(.*)$ ]]; then
      _k="${BASH_REMATCH[2]}"
      _v="${BASH_REMATCH[3]}"
      # 去掉首尾成对引号
      if [[ "$_v" =~ ^\"(.*)\"$ ]]; then
        _v="${BASH_REMATCH[1]}"
      elif [[ "$_v" =~ ^\'(.*)\'$ ]]; then
        _v="${BASH_REMATCH[1]}"
      fi
      # 若外部未显式设置，则采用 .env.local 的值
      if [[ -z "${!_k+x}" || -z "${!_k}" ]]; then
        export "$_k=$_v"
      fi
    fi
  done < "$_GO2_ENV_REPO_ROOT/.env.local"
fi

# 2. 板端默认连接参数
export GO2_BOARD_USER="${GO2_BOARD_USER:-lzq}"
export GO2_BOARD_IP="${GO2_BOARD_IP:-192.168.123.117}"
export GO2_BOARD_HOST="${GO2_BOARD_HOST:-${GO2_BOARD_USER}@${GO2_BOARD_IP}}"
export GO2_HOST_KEY_ALIAS="${GO2_HOST_KEY_ALIAS:-192.168.123.18}"
export GO2_RGBD_HOST="${GO2_RGBD_HOST:-$GO2_BOARD_IP}"
export GO2_RL_LOCAL_DOMAIN_ID="${GO2_RL_LOCAL_DOMAIN_ID:-10}"
export GO2_YOLOE_PORT="${GO2_YOLOE_PORT:-18875}"

# 3. 通过内核路由表自动探测通往板端的本机无线网卡名与本机 IP（彻底去除单人 .111 / wlp4s0 硬编码）
go2_detect_route_to_board() {
  local target_ip="${1:-$GO2_BOARD_IP}"
  /usr/bin/python3 - "$target_ip" <<'PYEOF' 2>/dev/null || true
import json, subprocess, sys
target = sys.argv[1]
try:
    raw = subprocess.check_output(["ip", "-j", "route", "get", target], text=True, timeout=3)
    rows = json.loads(raw)
    if rows:
        dev = str(rows[0].get("dev") or "")
        src = str(rows[0].get("prefsrc") or "")
        print(f"{dev} {src}")
except Exception:
    pass
PYEOF
}

if [[ -z "${GO2_DEV_IP:-}" || -z "${GO2_WIFI_IFACE:-}" ]]; then
  _det_dev=""
  _det_src=""
  read -r _det_dev _det_src <<< "$(go2_detect_route_to_board "$GO2_BOARD_IP")" || true
  if [[ -z "${GO2_WIFI_IFACE:-}" && -n "$_det_dev" && "$_det_dev" != "lo" ]]; then
    export GO2_WIFI_IFACE="$_det_dev"
  fi
  if [[ -z "${GO2_DEV_IP:-}" && -n "$_det_src" && "$_det_src" != "127.0.0.1" ]]; then
    export GO2_DEV_IP="$_det_src"
  fi
fi
export GO2_WIFI_IFACE="${GO2_WIFI_IFACE:-wlp4s0}"
export GO2_DEV_IP="${GO2_DEV_IP:-192.168.123.111}"

# 4. 自动探测 ROS 2 导航环境脚本 GO2_SETUP
if [[ -z "${GO2_SETUP:-}" ]]; then
  for _cand in \
    "${GO2_NAV_SETUP:-}" \
    "$HOME/EAI/go2/go2_ros2_nav/setup_go2_nav.sh" \
    "$_GO2_ENV_REPO_ROOT/../go2/go2_ros2_nav/setup_go2_nav.sh" \
    "$HOME/go2_ros2_nav/setup_go2_nav.sh" \
    "/opt/ros/humble/setup.bash"; do
    if [[ -n "$_cand" && -r "$_cand" ]]; then
      export GO2_SETUP="$_cand"
      break
    fi
  done
fi
export GO2_SETUP="${GO2_SETUP:-$HOME/EAI/go2/go2_ros2_nav/setup_go2_nav.sh}"
export GO2_NAV_SETUP="${GO2_NAV_SETUP:-$GO2_SETUP}"

# 5. 自动探测 YOLOE 推理 Python（conda isaaclab / yoloe 虚拟环境）
if [[ -z "${GO2_ISAACLAB_PY:-}" ]]; then
  for _py in \
    "$HOME/miniconda3/envs/isaaclab/bin/python" \
    "$HOME/anaconda3/envs/isaaclab/bin/python" \
    "$HOME/mambaforge/envs/isaaclab/bin/python" \
    "$HOME/miniforge3/envs/isaaclab/bin/python" \
    "${CONDA_PREFIX:-}/bin/python" \
    "/usr/bin/python3"; do
    if [[ -n "$_py" && -x "$_py" ]]; then
      export GO2_ISAACLAB_PY="$_py"
      break
    fi
  done
fi
export GO2_ISAACLAB_PY="${GO2_ISAACLAB_PY:-/usr/bin/python3}"

# 6. 自动推导 RViz 配置文件路径
if [[ -z "${GO2_RVIZ_CFG:-}" ]]; then
  _nav_dir="$(dirname -- "$GO2_SETUP")"
  if [[ -r "$_nav_dir/install/share/go2_slam/rviz/go2.rviz" ]]; then
    export GO2_RVIZ_CFG="$_nav_dir/install/share/go2_slam/rviz/go2.rviz"
  fi
fi
export GO2_RVIZ_CFG="${GO2_RVIZ_CFG:-$HOME/EAI/go2/go2_ros2_nav/install/share/go2_slam/rviz/go2.rviz}"

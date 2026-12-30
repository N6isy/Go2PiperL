#!/usr/bin/env bash
# ==============================================================================
# Go2 EDU (v19 RL) + PiPER-L 控制脚本
#
# 标准运行顺序：
#   1. ./go2piper.sh prepare        # 时钟/路由/无线转发/can0 + 板端双相机 + 监看台（不移动硬件）
#   2. ./go2piper.sh recover        # 确认卧倒空载后：机械臂使能回贴背平衡位 [0,61,-6,0,-50,0]°
#   3. ./go2piper.sh up             # 启动 T1板端RL -> T2雷达中继 -> T3桥接 -> T4定位 + 监看台 --rl
#   4. ./go2piper.sh stand          # 核验贴背联锁 -> RL 缓起进 RL_ACTIVE（确认 RViz 对齐）
#   5. ./go2piper.sh run 1          # 运行开放世界抓取（或 run 3 / run sweep）
#   6. ./go2piper.sh park           # 确认趴稳空载 -> 8% 柔速防砸收纳 -> 停板端相机
#   7. ./go2piper.sh down           # 按序停止 T4->T3->T2->T1 + 停监看台 -> 断电
# ==============================================================================
set -euo pipefail

REPO_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# 加载本机 .env.local 并自动探测本机 Wi-Fi IP / 网卡 / ROS2 / Python（彻底去单人硬编码）
# shellcheck source=scripts/load_local_env.sh
source "$REPO_ROOT/scripts/load_local_env.sh"

GO2_SETUP="$GO2_SETUP"
SYSTEM_PY="/usr/bin/python3"
ISAACLAB_PY="$GO2_ISAACLAB_PY"

BOARD_USER="$GO2_BOARD_USER"
BOARD_IP="$GO2_BOARD_IP"
BOARD_HOST="$GO2_BOARD_HOST"
HOST_KEY_ALIAS="$GO2_HOST_KEY_ALIAS"
DEV_IP="$GO2_DEV_IP"
RL_DOMAIN_ID="$GO2_RL_LOCAL_DOMAIN_ID"
LOCAL_DDS_XML="$REPO_ROOT/integration/config/cyclonedds_local_lo.xml"
BRIDGE_STATE_FILE="${GO2_RL_BRIDGE_STATE_FILE:-/tmp/go2_rl_bridge_state.json}"
TMUX_SESSION="${GO2_PIPER_TMUX_SESSION:-go2piper_rl}"
STACK_DIR="/tmp/go2piper_rl_stack"
YOLOE_PORT="$GO2_YOLOE_PORT"

# 构造纯净无 conda 的 PATH（根治 rviz2 GLXContext / rclpy 版本冲突）
clean_system_path() {
  local out="" part=""
  IFS=':' read -ra parts <<< "${PATH:-/usr/local/bin:/usr/bin:/bin}"
  for part in "${parts[@]}"; do
    [[ "$part" == *conda* || "$part" == *miniconda* || "$part" == *anaconda* ]] && continue
    out="${out:+${out}:}${part}"
  done
  printf '%s\n' "${out:-/usr/local/bin:/usr/bin:/bin}"
}

is_rl_bridge_fresh() {
  "$SYSTEM_PY" - "$BRIDGE_STATE_FILE" <<'PYEOF' 2>/dev/null
import json, sys, time
from pathlib import Path
p = Path(sys.argv[1])
if not p.is_file():
    sys.exit(1)
d = json.loads(p.read_text(encoding="utf-8"))
age = time.time() - float(d.get("wall_ts", 0.0))
sys.exit(0 if (d.get("tel_fresh") and 0.0 <= age <= 3.0) else 1)
PYEOF
}

read_rl_bridge_field() {
  local field="$1"
  "$SYSTEM_PY" - "$BRIDGE_STATE_FILE" "$field" <<'PYEOF' 2>/dev/null || true
import json, sys
from pathlib import Path
p = Path(sys.argv[1])
if not p.is_file():
    sys.exit(1)
d = json.loads(p.read_text(encoding="utf-8"))
v = d.get(sys.argv[2], "")
print("" if v is None else v)
PYEOF
}

run_in_rl_domain() {
  local clean_path
  clean_path="$(clean_system_path)"
  env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_PROMPT_MODIFIER -u VIRTUAL_ENV -u PYTHONHOME -u PYTHONPATH \
    PATH="$clean_path" \
    /bin/bash --noprofile --norc -c "
      set -eo pipefail
      export UNITREE_NET_IFACE=lo
      export ROS_DOMAIN_ID=\"$RL_DOMAIN_ID\"
      set +u
      source \"$GO2_SETUP\" >/dev/null
      set -u
      export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
      export UNITREE_NET_IFACE=lo
      export ROS_DOMAIN_ID=\"$RL_DOMAIN_ID\"
      export CYCLONEDDS_URI=\"file://$LOCAL_DDS_XML\"
      unset ROS_LOCALHOST_ONLY
      $*
    "
}

print_usage() {
  cat <<'EOF'
Go2 (v19 RL) + PiPER-L 控制台 (./go2piper.sh)

标准操作顺序：
  ./go2piper.sh prepare                 系统与通信准备：时钟/无线/can0 + 双相机 + 监看台（不移动硬件）
  ./go2piper.sh recover                 【会动臂】确认卧倒空载后：机械臂回贴背平衡位 [0,61,-6,0,-50,0]°
  ./go2piper.sh up [--no-rviz]          启动四路后台 (T1板端RL -> T2雷达中继 -> T3桥接 -> T4定位) + 监看台 --rl
  ./go2piper.sh stand                   【会起身】核验贴背联锁 -> RL 缓起进 RL_ACTIVE（确认 RViz 对齐）
  ./go2piper.sh run [1|3|sweep|<N>]     【会行走抓取】运行开放世界抓取（默认 1 件；0 或 sweep 为清场）
  ./go2piper.sh park                    【会动臂】确认趴稳空载 -> 8% 柔速防砸收纳 -> 停板端相机
  ./go2piper.sh down                    【安全收尾】若未趴稳先缓趴 -> 按序停 T4/T3/T2/T1 -> 停监看台 -> 断电提示

环境初始化与网络配置：
  ./go2piper.sh setup [--dry-run]       【环境初始化】自动探测本机环境写入 .env.local，并配置 SSH 指纹与免密登录
  ./go2piper.sh board-net-setup [--plan|--apply|--rollback]
                                        【板端无线路由】部署/预览/回滚板端多客户端 Wi-Fi 策略路由（开机自启）

常用辅助与单测命令：
  ./go2piper.sh lie                     【会缓趴】安全缓趴回 PASSIVE 并核验四小腿趴稳
  ./go2piper.sh grasp "<英文提示>" [--hover-only]
                                        【卧倒单抓】开放词汇正前方单件抓取（自动拉起/复用 :18875 YOLOE）
  ./go2piper.sh status                  纯只读体检：tmux 四路、RL 倾角/电量/温度、PiPER 贴背联锁、相机与 YOLOE
  ./go2piper.sh logs                    进入 4 分屏 tmux 实时查看 T1/T2/T3/T4 日志（Ctrl+B 后按 D 脱离）
  ./go2piper.sh rviz                    单独重新打开 RViz 窗口（Domain 10 隔离域，不影响后台定位与控制）
  ./go2piper.sh stock                   退出 RL 并恢复板端原厂 SportMode
  ./go2piper.sh help                    显示本帮助
EOF
}

cmd_prepare() {
  echo "===================================================================="
  echo "[1/3] 同步板端时钟、清理冲突路由、拉起无线 DDS 转发与 can0..."
  echo "===================================================================="
  (cd "$REPO_ROOT/manipulation/piper_l" && bash run_go2_host_prepare.sh --transport wireless)

  echo "===================================================================="
  echo "[2/3] 拉起板端双相机 (:5601/:18866) 与机械臂监视 (:18868)..."
  echo "===================================================================="
  local backend="sport"
  if is_rl_bridge_fresh; then
    backend="rl"
  fi
  (cd "$REPO_ROOT/manipulation/piper_l" && GO2_MOTION_BACKEND="$backend" bash run_go2.sh start --transport wireless)
  (cd "$REPO_ROOT/manipulation/piper_l" && GO2_MOTION_BACKEND="$backend" bash run_go2.sh status --transport wireless)

  echo "===================================================================="
  echo "[3/3] 启动实时任务监看台 (http://127.0.0.1:8765)..."
  echo "===================================================================="
  local dash_flag="--wireless"
  [[ "$backend" != "rl" ]] || dash_flag="--rl"
  (cd "$REPO_ROOT/integration" && GO2_MOTION_BACKEND="$backend" bash run_task_dashboard.sh --start "$dash_flag")

  echo ""
  echo "✅ [prepare 完成] 监看台: http://127.0.0.1:8765 | 腕相机: http://127.0.0.1:18866 | 监视: http://127.0.0.1:18868"
  echo "👉 下一步（确认 Go2 卧倒静止、夹爪空载、非示教模式后）：./go2piper.sh recover"
}

cmd_recover() {
  local backend="sport"
  if is_rl_bridge_fresh; then
    backend="rl"
  fi
  echo "[recover] 检测到当前后端: ${backend} -> 机械臂使能回贴背平衡位 [0°, 61°, -6°, 0°, -50°, 0°]..."
  (cd "$REPO_ROOT/manipulation/piper_l" && \
    GO2_MOTION_BACKEND="$backend" bash run_go2.sh recover --transport wireless --execute --confirm ATTENDED_GO2_PIPER "$@")
  echo "✅ [recover 完成] 机械臂已回贴背平衡折叠位。"
  if [[ "$backend" != "rl" ]]; then
    echo "👉 下一步：./go2piper.sh up"
  fi
}

cmd_up() {
  local use_rviz="true"
  local force_takeover="false"
  while (( $# > 0 )); do
    case "$1" in
      --no-rviz) use_rviz="false"; shift ;;
      --rviz) use_rviz="true"; shift ;;
      --force) force_takeover="true"; shift ;;
      *) echo "未知参数: $1（支持 --no-rviz / --force）" >&2; exit 2 ;;
    esac
  done

  command -v tmux >/dev/null 2>&1 || { echo "[ERROR] 未安装 tmux，请先 sudo apt install tmux" >&2; exit 2; }
  [[ -r "$GO2_SETUP" ]] || { echo "[ERROR] 缺少 ROS 2 环境脚本: $GO2_SETUP（请运行 ./go2piper.sh setup 检查 .env.local）" >&2; exit 2; }

  if tmux has-session -t "$TMUX_SESSION" 2>/dev/null; then
    echo "[INFO] RL 四联后台会话 '$TMUX_SESSION' 已在运行，避免重复启动冲突实例。"
    echo "       查看日志: ./go2piper.sh logs | 查看状态: ./go2piper.sh status | 安全关闭: ./go2piper.sh down"
    exit 0
  fi

  # 并发控制保护：若本机未运行 tmux，但板端已有运行中的 go2_rl_ctrl，默认阻断防多端冲突
  if [[ "$force_takeover" != "true" ]]; then
    local remote_rl_pids=""
    remote_rl_pids="$(ssh -S none -o BatchMode=yes -o StrictHostKeyChecking=yes -o "HostKeyAlias=$HOST_KEY_ALIAS" -o ConnectTimeout=4 \
      "$BOARD_HOST" "pgrep -f '[g]o2_rl_ctrl' || true" 2>/dev/null || true)"
    if [[ -n "$remote_rl_pids" ]]; then
      echo "❌ [并发防冲突阻断] 检测到板端 ($BOARD_IP) 已有运行中的 go2_rl_ctrl (PID: ${remote_rl_pids//$'\n'/, })！" >&2
      echo "   可能有其他终端正在控制机器人，为防止双端冲突已拒绝启动。" >&2
      echo "   请现场确认无人操作后，先在原终端执行 ./go2piper.sh down，或确认安全后加 --force 接管。" >&2
      exit 2
    fi
  fi

  local ts log_dir clean_path
  ts="$(date +%Y%m%d_%H%M%S)"
  log_dir="$STACK_DIR/logs/$ts"
  mkdir -p "$log_dir"
  ln -sfn "$log_dir" "$STACK_DIR/latest"
  clean_path="$(clean_system_path)"

  # 生成 4 路启动包装脚本，确保环境变量完全纯净无 conda 污染且全程 tee 落盘
  cat >"$log_dir/t1_board_rl.sh" <<EOF
#!/usr/bin/env bash
set -uo pipefail
echo "[T1] 连接板端 $BOARD_HOST 启动 500Hz v19 RL 控制器..."
ssh -t -S none -o StrictHostKeyChecking=yes -o HostKeyAlias=192.168.123.18 "$BOARD_HOST" \
  "cd /home/lzq/Project/go2_rl_deploy && bash scripts/run_rl_ctrl.sh" 2>&1 | tee "$log_dir/t1_board_rl.log"
echo "[T1] 进程已退出，按 Enter 关闭窗格。"
EOF

  cat >"$log_dir/t2_utlidar_relay.sh" <<EOF
#!/usr/bin/env bash
set -uo pipefail
export PATH="$clean_path"
unset CONDA_PREFIX CONDA_DEFAULT_ENV CONDA_PROMPT_MODIFIER VIRTUAL_ENV PYTHONHOME PYTHONPATH
set +u; source "$GO2_SETUP"; set -u
echo "[T2] 启动只读雷达双域中继 (Domain 0 -> TCP 19015 -> Domain $RL_DOMAIN_ID lo)..."
"$SYSTEM_PY" -u "$REPO_ROOT/integration/rl_utlidar_relay.py" 2>&1 | tee "$log_dir/t2_utlidar_relay.log"
EOF

  cat >"$log_dir/t3_rl_bridge.sh" <<EOF
#!/usr/bin/env bash
set -uo pipefail
export PATH="$clean_path"
unset CONDA_PREFIX CONDA_DEFAULT_ENV CONDA_PROMPT_MODIFIER VIRTUAL_ENV PYTHONHOME PYTHONPATH
export UNITREE_NET_IFACE=lo ROS_DOMAIN_ID="$RL_DOMAIN_ID"
set +u; source "$GO2_SETUP"; set -u
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export UNITREE_NET_IFACE=lo ROS_DOMAIN_ID="$RL_DOMAIN_ID"
export CYCLONEDDS_URI="file://$LOCAL_DDS_XML"
unset ROS_LOCALHOST_ONLY
echo "[T3] 启动 RL ROS2<->UDP 桥接器 (board=$BOARD_IP, Domain $RL_DOMAIN_ID lo)..."
"$SYSTEM_PY" -u "$REPO_ROOT/integration/rl_locomotion_bridge.py" --board-ip "$BOARD_IP" 2>&1 | tee "$log_dir/t3_rl_bridge.log"
EOF

  cat >"$log_dir/t4_localization.sh" <<EOF
#!/usr/bin/env bash
set -uo pipefail
export PATH="$clean_path"
unset CONDA_PREFIX CONDA_DEFAULT_ENV CONDA_PROMPT_MODIFIER VIRTUAL_ENV PYTHONHOME PYTHONPATH
export UNITREE_NET_IFACE=lo ROS_DOMAIN_ID="$RL_DOMAIN_ID"
set +u; source "$GO2_SETUP"; set -u
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export UNITREE_NET_IFACE=lo ROS_DOMAIN_ID="$RL_DOMAIN_ID"
export CYCLONEDDS_URI="file://$LOCAL_DDS_XML"
unset ROS_LOCALHOST_ONLY
echo "[T4] 启动 lab_full_v1 纯定位 (use_rl_odom:=true use_rviz:=$use_rviz, Domain $RL_DOMAIN_ID lo)..."
cd "$REPO_ROOT/integration"
ros2 launch "$REPO_ROOT/integration/front_basket_localization.launch.py" use_rl_odom:=true use_rviz:="$use_rviz" 2>&1 | tee "$log_dir/t4_localization.log"
EOF
  chmod +x "$log_dir"/t*.sh

  echo "===================================================================="
  echo "[up] 正在创建 4 窗格 tmux 会话 '$TMUX_SESSION'（日志: $log_dir）"
  echo "===================================================================="

  # 1) 启动 T1（板端 500Hz RL）
  tmux new-session -d -s "$TMUX_SESSION" -n "rl_stack" "bash '$log_dir/t1_board_rl.sh'"
  tmux set-option -t "$TMUX_SESSION" pane-border-status top >/dev/null 2>&1 || true
  tmux set-option -t "$TMUX_SESSION" remain-on-exit on >/dev/null 2>&1 || true
  tmux select-pane -t "${TMUX_SESSION}:0.0" -T "T1:板端500Hz_RL"
  echo "  [1/4] T1 板端 500Hz go2_rl_ctrl 已拉起，等待板端初始化 (2.0s)..."
  sleep 2.0

  # 2) 启动 T2（雷达双域中继）并等待 TCP 19015 监听
  tmux split-window -h -t "${TMUX_SESSION}:0.0" "bash '$log_dir/t2_utlidar_relay.sh'"
  tmux select-pane -t "${TMUX_SESSION}:0.1" -T "T2:雷达双域中继"
  echo "  [2/4] T2 雷达双域中继已拉起，等待 127.0.0.1:19015 就绪..."
  local t2_ok=false
  for _ in $(seq 1 20); do
    if "$SYSTEM_PY" -c "import socket; s=socket.create_connection(('127.0.0.1',19015),0.2); s.close()" 2>/dev/null; then
      t2_ok=true
      break
    fi
    sleep 0.5
  done
  if [[ "$t2_ok" == true ]]; then
    echo "        ✅ T2 雷达中继端口 19015 已就绪"
  else
    echo "        ⚠️  T2 端口 19015 在 10s 内未响应，请稍后运行 ./go2piper.sh logs 检查 T2"
  fi

  # 3) 启动 T3（RL UDP↔ROS2 桥接）并强等 tel_fresh=true
  tmux split-window -v -t "${TMUX_SESSION}:0.0" "bash '$log_dir/t3_rl_bridge.sh'"
  tmux select-pane -t "${TMUX_SESSION}:0.2" -T "T3:RL桥接(Domain${RL_DOMAIN_ID})"
  echo "  [3/4] T3 RL 桥接器已拉起，等待板端 UDP 遥测 (tel_fresh=true)..."
  local t3_ok=false
  for _ in $(seq 1 30); do
    if is_rl_bridge_fresh; then
      t3_ok=true
      break
    fi
    sleep 0.5
  done
  if [[ "$t3_ok" != true ]]; then
    echo "  ❌ [ERROR] 15s 内未收到板端 RL 遥测！请运行 ./go2piper.sh logs 检查 T1/T3 报错。" >&2
    exit 1
  fi
  local fsm soc pv tilt
  fsm="$(read_rl_bridge_field fsm_name)"
  soc="$(read_rl_bridge_field soc)"
  pv="$(read_rl_bridge_field power_v)"
  tilt="$(read_rl_bridge_field tilt_deg)"
  echo "        ✅ T3 RL 遥测已连通: fsm=${fsm} | soc=${soc}% | V=${pv}V | tilt=${tilt}°"

  # 4) 启动 T4（lab_full_v1 纯定位 + RViz）
  tmux split-window -v -t "${TMUX_SESSION}:0.1" "bash '$log_dir/t4_localization.sh'"
  tmux select-pane -t "${TMUX_SESSION}:0.3" -T "T4:纯定位+RViz(Domain${RL_DOMAIN_ID})"
  tmux select-layout -t "${TMUX_SESSION}:0" tiled >/dev/null 2>&1 || true
  echo "  [4/4] T4 lab_full_v1 纯定位已拉起 (use_rl_odom:=true, use_rviz:=$use_rviz)"

  # 5) 确保监看台运行在 --rl (Domain 10 / lo) 隔离域
  echo "  [5/5] 切换/确认监看台运行在 --rl (Domain ${RL_DOMAIN_ID} / lo) 隔离域..."
  (cd "$REPO_ROOT/integration" && GO2_MOTION_BACKEND=rl bash run_task_dashboard.sh --start --rl)

  echo ""
  echo "✅ [up 完成] 后台服务与监看台 (http://127.0.0.1:8765) 已就绪。"
  echo "👉 查看 4 路实时日志: ./go2piper.sh logs （退出查看按 Ctrl+B 再按 D）"
  echo "👉 下一步（确认周围清空、机械臂已贴背）：./go2piper.sh stand"
}

cmd_stand() {
  is_rl_bridge_fresh || { echo "[ERROR] RL 桥接未就绪，请先运行 ./go2piper.sh up" >&2; exit 1; }
  echo "[stand] 正在核验机械臂贴背联锁并 RL 缓起进入 RL_ACTIVE..."
  run_in_rl_domain "\"$SYSTEM_PY\" \"$REPO_ROOT/integration/rl_locomotion_bridge.py\" --cli stand"
  sleep 2
  run_in_rl_domain "\"$SYSTEM_PY\" \"$REPO_ROOT/integration/rl_locomotion_bridge.py\" --cli status"
  echo "[stand] 正在等待 2.5s 激光刷新并自动检测地图定位状态..."
  if loc_out="$(run_in_rl_domain "\"$SYSTEM_PY\" \"$REPO_ROOT/integration/check_return_localization.py\" --timeout 3.5" 2>&1)"; then
    echo "✅ [stand & 定位完成] $(printf '%s\n' "$loc_out" | tail -n 1)"
    echo "👉 可直接运行任务: ./go2piper.sh run 1 （或 run 3 / run 4）"
  else
    echo "⚠️  [stand 已完成，但还需在 RViz 确认一次初始定位]："
    printf '%s\n' "$loc_out" | grep -E "定位门禁阻断|RETURN LOCALIZATION" | sed 's/^/   /' || true
    echo "👉 请在 RViz 顶部点击绿色 '2D Pose Estimate' 箭头将激光轮廓与墙体对齐后，再执行 ./go2piper.sh run"
  fi
}

cmd_lie() {
  is_rl_bridge_fresh || { echo "[ERROR] RL 桥接未就绪" >&2; exit 1; }
  echo "[lie] 正在执行 RL 安全缓趴并核验 PASSIVE + 四小腿趴稳..."
  run_in_rl_domain "\"$SYSTEM_PY\" \"$REPO_ROOT/integration/rl_locomotion_bridge.py\" --cli lie"
  echo "✅ [lie 完成] Go2 已确认处于 PASSIVE 趴稳态。"
}

cmd_run() {
  local target_arg="${1:-1}"
  if (( $# > 0 )); then shift; fi
  local target_count="$target_arg"
  if [[ "$target_arg" == "sweep" || "$target_arg" == "all" ]]; then
    target_count="0"
  fi
  if ! [[ "$target_count" =~ ^[0-9]+$ ]]; then
    echo "用法: ./go2piper.sh run [1|3|sweep|<非负整数>] [额外透传参数...]" >&2
    exit 2
  fi

  if ! is_rl_bridge_fresh; then
    echo "[ERROR] RL 桥接遥测未就绪！请先运行 ./go2piper.sh up" >&2
    exit 1
  fi
  local fsm
  fsm="$(read_rl_bridge_field fsm_name)"
  if [[ "$fsm" != "RL_ACTIVE" ]]; then
    echo "[BLOCKED] 当前 RL 底盘处于 '${fsm}'（非 RL_ACTIVE），fresh_lidar_cloud 在卧倒态会冻结 /scan！" >&2
    echo "👉 请先运行: ./go2piper.sh stand" >&2
    echo "   确认 RViz 激光刷新对齐后，再运行: ./go2piper.sh run ${target_arg}" >&2
    exit 2
  fi

  local is_dry_run=false arg
  for arg in "$@"; do
    [[ "$arg" != "--dry-run" ]] || is_dry_run=true
  done
  if [[ "$is_dry_run" == false && "${GO2_SKIP_CLI_LOC_PRECHECK:-0}" != "1" ]]; then
    echo "[run] 预检地图定位与 RViz 初始位姿对齐状态..."
    local loc_out=""
    if ! loc_out="$(run_in_rl_domain "\"$SYSTEM_PY\" \"$REPO_ROOT/integration/check_return_localization.py\" --timeout 4.0" 2>&1)"; then
      echo "❌ [启动阻断：地图定位尚未对齐确认]" >&2
      printf '%s\n' "$loc_out" | grep -E "定位门禁阻断|RETURN LOCALIZATION" | sed 's/^/  /' >&2 || printf '  %s\n' "$loc_out" >&2
      echo "👉 操作步骤：打开 RViz（若窗口关闭可运行 ./go2piper.sh rviz）-> 点击顶部绿色 '2D Pose Estimate' 箭头 -> 在地图上按机器狗真实位置与朝向拉箭头使激光与黑色墙体重合 -> 重新运行 ./go2piper.sh run ${target_arg}" >&2
      exit 2
    fi
    echo "  ✅ $(printf '%s\n' "$loc_out" | tail -n 1)"
  fi

  echo "[run] 启动开放世界抓取任务 (backend=rl, target_count=${target_count})..."
  exec bash "$REPO_ROOT/integration/open_trash/run_open_trash_mission.sh" \
    --motion-backend rl \
    --target-count "$target_count" \
    --execute --confirm OPEN_TRASH_MISSION "$@"
}

cmd_grasp() {
  if (( $# < 1 )); then
    echo "用法: ./go2piper.sh grasp \"<英文提示词，如 crumpled paper ball>\" [--hover-only] [其他 run_go2.sh 参数]" >&2
    exit 2
  fi
  local prompt="$1"; shift
  local obj_slug
  obj_slug="$(printf '%s' "$prompt" | tr '[:upper:] ' '[:lower:]_' | tr -cd 'a-z0-9_')"
  [[ -n "$obj_slug" ]] || obj_slug="open_target"

  if ! curl -sf "http://127.0.0.1:${YOLOE_PORT}/health" >/dev/null 2>&1; then
    echo "[grasp] 本机 :${YOLOE_PORT} YOLOE 服务未运行，正在后台拉起..."
    mkdir -p "$STACK_DIR"
    nohup "$ISAACLAB_PY" "$REPO_ROOT/vision/open_vocab_yoloe_server.py" \
      --config "$REPO_ROOT/vision/config/open_trash_prompts.yaml" --host 0.0.0.0 --port "$YOLOE_PORT" \
      >"$STACK_DIR/yoloe_server.log" 2>&1 </dev/null &
    for _ in $(seq 1 40); do
      curl -sf "http://127.0.0.1:${YOLOE_PORT}/health" >/dev/null 2>&1 && break
      sleep 0.5
    done
    curl -sf "http://127.0.0.1:${YOLOE_PORT}/health" >/dev/null 2>&1 || {
      echo "[ERROR] YOLOE 服务启动失败，请查看 $STACK_DIR/yoloe_server.log" >&2
      exit 2
    }
  fi

  local backend="sport"
  is_rl_bridge_fresh && backend="rl"
  echo "[grasp] 卧倒正前方开放词汇单抓: prompt='${prompt}' (slug=${obj_slug}, backend=${backend})"
  (cd "$REPO_ROOT/manipulation/piper_l" && \
    GO2_MOTION_BACKEND="$backend" bash run_go2.sh start --transport wireless --fast-prepare \
      --grasp-backend grasp6dof --grasp-mode auto_geometry \
      --vision-backend dev_yoloe --vision-url "http://${DEV_IP}:${YOLOE_PORT}/infer_wrist" \
      --target-prompt "$prompt" --object "$obj_slug" \
      --side front --sdk-checked-waypoints --execute --confirm ATTENDED_GO2_PIPER "$@")
}

cmd_status() {
  echo "==================== Go2 + PiPER-L 系统只读体检 ===================="
  if command -v tmux >/dev/null 2>&1 && tmux has-session -t "$TMUX_SESSION" 2>/dev/null; then
    echo "[tmux 会话] '$TMUX_SESSION' 运行中："
    tmux list-panes -t "${TMUX_SESSION}:0" -F "  - Pane #{pane_index} (#{pane_title}): pid=#{pane_pid} dead=#{pane_dead}"
  else
    echo "[tmux 会话] '$TMUX_SESSION' 未运行"
  fi

  echo "[RL 桥接遥测]"
  "$SYSTEM_PY" - "$BRIDGE_STATE_FILE" <<'PYEOF'
import json, sys, time
from pathlib import Path
p = Path(sys.argv[1])
if not p.is_file():
    print("  未发现 /tmp/go2_rl_bridge_state.json（RL 桥接未运行）")
else:
    d = json.loads(p.read_text(encoding="utf-8"))
    age = time.time() - float(d.get("wall_ts", 0.0))
    fresh = bool(d.get("tel_fresh")) and 0.0 <= age <= 3.0
    print(f"  fresh={fresh} (age={age:.2f}s) | fsm={d.get('fsm_name')} | tilt={d.get('tilt_deg', 0):.1f}° | soc={d.get('soc')}% | V={d.get('power_v', 0):.2f}V | max_temp={d.get('max_temp')}°C | prone={d.get('prone_verified')}")
PYEOF

  echo "[PiPER-L 贴背安全联锁]"
  if "$SYSTEM_PY" "$REPO_ROOT/integration/piper_return_guard.py" --check-piper-carry 2>&1 | sed 's/^/  /'; then
    :
  fi

  echo "[地图定位状态 (Domain ${RL_DOMAIN_ID})]"
  if loc_st="$(run_in_rl_domain "\"$SYSTEM_PY\" \"$REPO_ROOT/integration/check_return_localization.py\" --timeout 2.0" 2>&1)"; then
    echo "  ✅ $(printf '%s\n' "$loc_st" | tail -n 1)"
  else
    printf '%s\n' "$loc_st" | grep -E "定位门禁阻断|RETURN LOCALIZATION" | sed 's/^/  ⚠️  /' || echo "  ⚠️  定位未就绪"
  fi

  echo "[监看台 & 视觉服务]"
  bash "$REPO_ROOT/integration/run_task_dashboard.sh" --status | sed 's/^/  /'
  if curl -sf "http://127.0.0.1:${YOLOE_PORT}/health" >/dev/null 2>&1; then
    echo "  YOLOE :${YOLOE_PORT} = 在线"
  else
    echo "  YOLOE :${YOLOE_PORT} = 未启动（run/grasp 时会自动拉起）"
  fi
  echo "===================================================================="
}

cmd_logs() {
  if ! tmux has-session -t "$TMUX_SESSION" 2>/dev/null; then
    echo "[INFO] 会话 '$TMUX_SESSION' 未在运行。"
    if [[ -L "$STACK_DIR/latest" ]]; then
      echo "       最近一次日志目录: $(readlink -f "$STACK_DIR/latest")"
    fi
    exit 1
  fi
  echo "即将进入 4 窗格实时日志界面（按 Ctrl+B 后再按 D 可安全脱离，不影响后台运行）..."
  sleep 0.6
  exec tmux attach-session -t "$TMUX_SESSION"
}

cmd_down() {
  echo "===================================================================="
  echo "[down] 正在按安全逆序关闭 RL 底座与监看台..."
  echo "===================================================================="
  if is_rl_bridge_fresh; then
    local fsm
    fsm="$(read_rl_bridge_field fsm_name)"
    if [[ "$fsm" != "PASSIVE" ]]; then
      echo "  [1/4] 检测到 Go2 当前处于 '$fsm'，先执行 RL 安全缓趴确认 PASSIVE..."
      run_in_rl_domain "\"$SYSTEM_PY\" \"$REPO_ROOT/integration/rl_locomotion_bridge.py\" --cli lie" || {
        echo "  ⚠️  缓趴回执异常，请手握遥控器确认 Go2 已趴稳再按 Enter 继续停止后台（或 Ctrl+C 取消）" >&2
        read -r _
      }
    else
      echo "  [1/4] Go2 已确认处于 PASSIVE 趴稳态。"
    fi
  else
    echo "  [1/4] RL 桥接未在线，跳过缓趴指令。"
  fi

  if command -v tmux >/dev/null 2>&1 && tmux has-session -t "$TMUX_SESSION" 2>/dev/null; then
    echo "  [2/4] 按安全逆序关闭 T4(纯定位) -> T3(RL桥接) -> T2(雷达中继)..."
    tmux send-keys -t "${TMUX_SESSION}:0.3" C-c 2>/dev/null || true
    sleep 1.5
    tmux send-keys -t "${TMUX_SESSION}:0.2" C-c 2>/dev/null || true
    sleep 1.0
    tmux send-keys -t "${TMUX_SESSION}:0.1" C-c 2>/dev/null || true
    sleep 1.0
    echo "  [3/4] 向 T1(板端 500Hz RL) 发送单次 SIGINT 触发板端保护退出 (等待 3.5s)..."
    tmux send-keys -t "${TMUX_SESSION}:0.0" C-c 2>/dev/null || true
    sleep 3.5
    tmux kill-session -t "$TMUX_SESSION" 2>/dev/null || true
  else
    echo "  [2/4] tmux 会话 '$TMUX_SESSION' 未运行，无需清理。"
  fi

  echo "  [4/4] 停止本机任务监看台 (:8765)..."
  (cd "$REPO_ROOT/integration" && bash run_task_dashboard.sh --stop) || true

  echo ""
  echo "✅ [down 完成] RL 四联后台与监看台已全部安全退出。"
  echo "👉 若刚才已执行过 ./go2piper.sh park，现在即可按顺序安全断电（先关 Go2 主电源 -> 再拉断空开）；"
  echo "   若尚未收纳机械臂，请先执行 ./go2piper.sh stock 恢复原厂态后再执行 ./go2piper.sh park。"
}

cmd_park() {
  local backend="sport"
  if is_rl_bridge_fresh; then
    backend="rl"
    local fsm
    fsm="$(read_rl_bridge_field fsm_name)"
    if [[ "$fsm" != "PASSIVE" ]]; then
      echo "[BLOCKED] Go2 当前处于 '${fsm}'（非 PASSIVE），禁止在站立状态执行机械臂关机收纳！" >&2
      echo "👉 请先运行 ./go2piper.sh lie 缓趴到位，再运行 ./go2piper.sh park。" >&2
      exit 2
    fi
  fi
  echo "[park] 已确认 Go2 卧倒静止、请确保夹爪空载且非示教模式；8% 柔速收纳至 [0°, 1°, -1°, 0°, 27°, 0°] (backend=${backend})..."
  (cd "$REPO_ROOT/manipulation/piper_l" && \
    GO2_MOTION_BACKEND="$backend" bash run_go2.sh park --transport wireless --execute --confirm ATTENDED_GO2_PIPER "$@")
  echo "[park] 正在停止板端相机服务..."
  (cd "$REPO_ROOT/manipulation/piper_l" && bash run_go2.sh stop --transport wireless) || true
  echo ""
  echo "✅ [park 完成] 机械臂已靠稳且板端相机已停止。"
  if tmux has-session -t "$TMUX_SESSION" 2>/dev/null; then
    echo "👉 下一步（安全关闭 RL 后台与监看台）：./go2piper.sh down"
  else
    echo "👉 现在请按以下顺序安全断电："
    echo "   1. 先关闭 Go2 整机电源，等待机身与 Orin 扩展坞指示灯完全熄灭；"
    echo "   2. 再将施耐德直流空开拉至 OFF。"
  fi
}

cmd_rviz() {
  local rviz_cfg="${GO2_RVIZ_CFG:-$(dirname -- "$GO2_SETUP")/install/share/go2_slam/rviz/go2.rviz}"
  local clean_path
  clean_path="$(clean_system_path)"
  mkdir -p "$STACK_DIR"
  echo "[rviz] 正在 Domain ${RL_DOMAIN_ID} (lo) 独立启动 RViz 窗口（不影响后台定位与 RL 控制）..."
  nohup env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_PROMPT_MODIFIER -u VIRTUAL_ENV -u PYTHONHOME -u PYTHONPATH \
    PATH="$clean_path" \
    /bin/bash --noprofile --norc -c "
      set -eo pipefail
      export UNITREE_NET_IFACE=lo ROS_DOMAIN_ID=\"$RL_DOMAIN_ID\"
      set +u; source \"$GO2_SETUP\" >/dev/null; set -u
      export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
      export UNITREE_NET_IFACE=lo ROS_DOMAIN_ID=\"$RL_DOMAIN_ID\"
      export CYCLONEDDS_URI=\"file://$LOCAL_DDS_XML\"
      unset ROS_LOCALHOST_ONLY
      exec rviz2 -d \"$rviz_cfg\"
    " >"$STACK_DIR/rviz_standalone.log" 2>&1 </dev/null &
  echo "✅ [rviz 已启动] PID=$!（日志: $STACK_DIR/rviz_standalone.log）"
}

cmd_setup() {
  local dry_run="false"
  while (( $# > 0 )); do
    case "$1" in
      --dry-run) dry_run="true"; shift ;;
      --board-ip) BOARD_IP="$2"; BOARD_HOST="${BOARD_USER}@${BOARD_IP}"; shift 2 ;;
      *) echo "用法: ./go2piper.sh setup [--dry-run] [--board-ip <IP>]" >&2; exit 2 ;;
    esac
  done

  echo "===================================================================="
  echo "[setup] Go2PiperL 首次接入向导（自动探测本机环境 + SSH 指纹与免密配置）"
  echo "===================================================================="
  echo "  板端地址       : $BOARD_HOST (HostKeyAlias=$HOST_KEY_ALIAS)"
  echo "  本机无线出接口 : ${GO2_WIFI_IFACE} (本机 IP: ${DEV_IP})"
  echo "  ROS 2 导航脚本 : ${GO2_SETUP} ($( [[ -r "$GO2_SETUP" ]] && echo '已找到' || echo '未找到，请按需在 .env.local 填写' ))"
  echo "  YOLOE Python   : ${ISAACLAB_PY} ($( [[ -x "$ISAACLAB_PY" ]] && echo '可执行' || echo '不可执行，请在 .env.local 填写' ))"
  echo "  RViz 配置      : ${GO2_RVIZ_CFG}"

  if [[ "$dry_run" == "true" ]]; then
    echo ""
    echo "[DRY-RUN] 未写入 .env.local，也未连接板端或修改 ~/.ssh。"
    return 0
  fi

  local env_file="$REPO_ROOT/.env.local"
  if [[ ! -f "$env_file" ]]; then
    cat >"$env_file" <<EOF
# 由 ./go2piper.sh setup 自动生成（已加入 .gitignore，不会上传到 GitHub）
GO2_BOARD_USER=$BOARD_USER
GO2_BOARD_IP=$BOARD_IP
GO2_HOST_KEY_ALIAS=$HOST_KEY_ALIAS
# 留空 GO2_WIFI_IFACE 与 GO2_DEV_IP，以便每次连屋子 Wi-Fi 自动探测动态 DHCP IP
GO2_SETUP=$GO2_SETUP
GO2_ISAACLAB_PY=$ISAACLAB_PY
GO2_RVIZ_CFG=$GO2_RVIZ_CFG
GO2_DEPTH_FOREGROUND_ENABLE=1
EOF
    echo "✅ 已生成本机配置文件: $env_file"
  else
    echo "ℹ️  保留已有本机配置文件: $env_file"
  fi

  mkdir -p "$HOME/.ssh"
  chmod 700 "$HOME/.ssh"
  local pub_key=""
  for k in "$HOME/.ssh/id_ed25519.pub" "$HOME/.ssh/id_rsa.pub"; do
    if [[ -f "$k" ]]; then
      pub_key="$k"
      break
    fi
  done
  if [[ -z "$pub_key" ]]; then
    echo "[setup] 未发现本机 SSH 公钥，正在生成 ~/.ssh/id_ed25519 ..."
    ssh-keygen -t ed25519 -N "" -f "$HOME/.ssh/id_ed25519"
    pub_key="$HOME/.ssh/id_ed25519.pub"
  fi

  echo "[setup] 正在扫描并登记板端主机指纹 (HostKeyAlias=$HOST_KEY_ALIAS)..."
  local scanned=""
  if ! scanned="$(ssh-keyscan -T 5 -t ed25519,rsa "$BOARD_IP" 2>/dev/null)" || [[ -z "$scanned" ]]; then
    echo "❌ 无法连接板端 $BOARD_IP:22！" >&2
    echo "   请检查：1) 本机是否已连接实验室 Wi-Fi；2) 机器狗是否已开机；3) 板端是否已运行过一次 ./go2piper.sh board-net-setup --apply。" >&2
    exit 1
  fi
  local known="$HOME/.ssh/known_hosts"
  touch "$known"
  chmod 600 "$known"
  ssh-keygen -R "$HOST_KEY_ALIAS" -f "$known" >/dev/null 2>&1 || true
  ssh-keygen -R "$BOARD_IP" -f "$known" >/dev/null 2>&1 || true
  printf '%s\n' "$scanned" >> "$known"
  printf '%s\n' "$scanned" | sed "s/^${BOARD_IP} /${HOST_KEY_ALIAS} /" >> "$known"

  if ssh -S none -o BatchMode=yes -o StrictHostKeyChecking=yes -o "HostKeyAlias=$HOST_KEY_ALIAS" -o ConnectTimeout=5 "$BOARD_HOST" true 2>/dev/null; then
    echo "✅ SSH 免密与指纹校验已就绪，无需重复上传公钥！"
  else
    echo "[setup] 正在上传本机 SSH 公钥到板端（接下来请输入一次板端 lzq 登录密码）..."
    ssh-copy-id -i "$pub_key" -o StrictHostKeyChecking=yes -o "HostKeyAlias=$HOST_KEY_ALIAS" "$BOARD_HOST"
    ssh -S none -o BatchMode=yes -o StrictHostKeyChecking=yes -o "HostKeyAlias=$HOST_KEY_ALIAS" -o ConnectTimeout=5 "$BOARD_HOST" true
    echo "✅ SSH 免密与指纹配置完成！"
  fi

  echo ""
  echo "🎉 [setup 完成] 您现在可以直接按标准 7 步运行项目："
  echo "   ./go2piper.sh prepare -> recover -> up -> stand -> run 1 -> park -> down"
}

cmd_board_net_setup() {
  local action="plan"
  while (( $# > 0 )); do
    case "$1" in
      --plan) action="plan"; shift ;;
      --apply) action="apply"; shift ;;
      --rollback) action="rollback"; shift ;;
      *) echo "用法: ./go2piper.sh board-net-setup [--plan | --apply | --rollback]" >&2; exit 2 ;;
    esac
  done

  local script_local="$REPO_ROOT/integration/hardware/wifi/board_multi_client_routing.py"
  if [[ "$action" == "plan" ]]; then
    echo "[board-net-setup] 只读预演板端多客户端 Wi-Fi 策略路由方案（不修改板端）："
    "$SYSTEM_PY" "$script_local"
    echo ""
    echo "👉 确认无误且板端在线后，执行以下命令一键部署到板端并开机自启："
    echo "   ./go2piper.sh board-net-setup --apply"
    return 0
  fi

  echo "[board-net-setup] 正在上传 board_multi_client_routing.py 至板端 ($BOARD_HOST)..."
  scp -o BatchMode=yes -o StrictHostKeyChecking=yes -o "HostKeyAlias=$HOST_KEY_ALIAS" -o ConnectTimeout=5 \
    "$script_local" "${BOARD_HOST}:/tmp/board_multi_client_routing.py"

  if [[ "$action" == "apply" ]]; then
    echo "[board-net-setup] 即将安装板端多客户端策略路由与开机自启服务（以下 sudo 提示输入板端 lzq 密码）："
    ssh -t -S none -o BatchMode=yes -o StrictHostKeyChecking=yes -o "HostKeyAlias=$HOST_KEY_ALIAS" "$BOARD_HOST" \
      "sudo /usr/bin/python3 /tmp/board_multi_client_routing.py --install-systemd --apply --confirm ENABLE_BOARD_MULTI_CLIENT_WIFI"
    echo "✅ [board-net-setup 完成] 同一局域网 Wi-Fi 下的开发机均可直接通过 SSH 与无线端口双向通信 $BOARD_IP。"
  else
    echo "[board-net-setup] 即将回滚板端多机策略路由（以下 sudo 提示输入板端 lzq 密码）："
    ssh -t -S none -o BatchMode=yes -o StrictHostKeyChecking=yes -o "HostKeyAlias=$HOST_KEY_ALIAS" "$BOARD_HOST" \
      "sudo /usr/bin/python3 /tmp/board_multi_client_routing.py --rollback --confirm ENABLE_BOARD_MULTI_CLIENT_WIFI"
    echo "✅ [board-net-setup 已回滚]"
  fi
}

cmd_stock() {
  echo "[stock] 先安全关闭本地 RL 底座..."
  cmd_down
  echo "[stock] 调用板端 switch_to_stock_sportmode.sh 恢复原厂 SportMode..."
  ssh -t -S none -o StrictHostKeyChecking=yes -o "HostKeyAlias=$HOST_KEY_ALIAS" "$BOARD_HOST" \
    "cd /home/lzq/Project/go2_rl_deploy && bash scripts/switch_to_stock_sportmode.sh"
  echo "✅ [stock 完成] 板端已恢复原厂 SportMode。"
}

main() {
  local cmd="${1:-help}"
  if (( $# > 0 )); then shift; fi
  case "$cmd" in
    setup) cmd_setup "$@" ;;
    board-net-setup) cmd_board_net_setup "$@" ;;
    prepare) cmd_prepare "$@" ;;
    recover) cmd_recover "$@" ;;
    up) cmd_up "$@" ;;
    stand) cmd_stand "$@" ;;
    lie) cmd_lie "$@" ;;
    run) cmd_run "$@" ;;
    grasp) cmd_grasp "$@" ;;
    status) cmd_status "$@" ;;
    logs|attach) cmd_logs "$@" ;;
    rviz) cmd_rviz "$@" ;;
    down) cmd_down "$@" ;;
    park) cmd_park "$@" ;;
    stock) cmd_stock "$@" ;;
    -h|--help|help) print_usage ;;
    *)
      echo "未知子命令: $cmd" >&2
      print_usage >&2
      exit 2
      ;;
  esac
}

main "$@"

# Go2PiperL — Unitree Go2 (RL Locomotion) + PiPER-L Open-Vocabulary Mobile Manipulation

基于 **Unitree Go2 EDU（v19 RL 运控）+ AgileX PiPER-L 6-DoF 机械臂** 的开放世界多目标移动抓取与自动返篮投放系统。

## 模块说明

| 模块 | 路径 | 职责 |
| :--- | :--- | :--- |
| **系统控制入口** | `go2piper.sh`、`scripts/load_local_env.sh` | 统一命令行入口，支持 `setup / board-net-setup / prepare / recover / up / stand / run / grasp / status / logs / rviz / park / down / stock` 及多机自动环境探测 |
| **开放世界编排** | `integration/open_trash/`、`integration/patrol_controller.py` | 定额/清场任务状态机（`open_trash_mission.py`）、三观察站 360° 巡检、双通道视觉检测流（`front_yoloe_detector.py`）与 3D 无类别空间位置锁 |
| **RL 运控与底盘执行** | `integration/rl_*.py`、`integration/basket_return_controller.py` | 50Hz UDP RL 桥接（`Domain 10 / lo` 隔离域）、视觉靠近与 `0.60m` 近距细看纠偏、统一四阶段返篮（捕获弧 + 连续视觉伺服 + 静止收口） |
| **PiPER-L 6-DoF 抓取** | `manipulation/piper_l/` | 板端 CAN 控制、点云 6-DoF 抓取（`auto_geometry`）、MoveIt 防撞校验与异常自动收臂 |
| **开放词汇与深度视觉** | `vision/` | 常驻单份显存 YOLOE-11m-seg 推理服务（`:18875`）+ 实时 RANSAC 地平面 3D 前景物体检测（`depth_foreground_detector.py`） |
| **实时任务监看台** | `integration/task_dashboard.py`、`integration/dashboard/` | 纯只读监控页面（`:8765`）：12 路电机温度/力矩/电量、RL 与 PiPER 联锁状态、双路相机与 2D 战术地图 |

## 安全约束

1. **机械臂贴背平衡位**：行走、起立与携物期间固定保持 `[0.0°, 61.0°, -6.0°, 0.0°, -50.0°, 0.0°]`；关机收纳位为 `[0.0°, 1.0°, -1.0°, 0.0°, 27.0°, 0.0°]`。
2. **起立机械臂联锁**：`rl_locomotion_bridge.py` (`/go2_rl/stand_up`) 与 `open_trash_mission.py` 均强制核验机械臂贴背状态，未贴背禁止 Go2 起立。
3. **异常自动收臂**：`run_grasp6dof_cycle.py` 与 `piper_basket_drop.py` 任意阶段异常自动收回贴背位；回收失败时触发 `ARM_NOT_STOWED_SAFE_STOP` 拒绝起立。
4. **标定哈希锁**：`manipulation/piper_l/config/go2_stationary_scene.json` 中 7 个 `preserved_sha256` 与 11 个 `source_sha256` 文件受只读校验保护。

## 环境初始化

### 1. 板端无线路由配置
为使同一局域网 Wi-Fi 下的开发机均可直接通过 SSH 与无线端口访问板端（`192.168.123.117`），同时保障板端 `eth0` 与 Go2 本体主控（`192.168.123.161`）内网通信不受影响，在板端在线时执行：
```bash
./go2piper.sh board-net-setup --plan     # 预览策略路由与分流规则
./go2piper.sh board-net-setup --apply    # 部署并启用开机自启（支持 --rollback 回滚）
```

### 2. 开发机初始化
```bash
git clone https://github.com/N6isy/Go2PiperL.git
cd Go2PiperL
./go2piper.sh setup                      # 自动探测本机网络、ROS 2 与 Python 路径生成 .env.local，并配置 SSH 指纹与免密登录
```
> 本机配置保存在 `.env.local`（已被 `.gitignore` 忽略，模板见 `.env.example`）；留空 `GO2_DEV_IP` 与 `GO2_WIFI_IFACE` 时，脚本会在运行时自动从系统路由获取本机无线 IP，无需绑定固定 IP。

## 运行步骤

详细上电规范、参数说明与故障排查请见：[docs/GO2_PIPER_FULL_PATROL_OPERATOR_MANUAL_CN.md](docs/GO2_PIPER_FULL_PATROL_OPERATOR_MANUAL_CN.md)。

```bash
./go2piper.sh prepare        # 系统与通信准备 + 板端双相机 + 监看台 (http://127.0.0.1:8765)
./go2piper.sh recover        # 确认卧倒空载后：机械臂回贴背平衡位
./go2piper.sh up             # 启动 RL 控制器、雷达中继、UDP 桥接、纯定位与监看台隔离域（含多人防抢占检查）
./go2piper.sh stand          # 校验贴背后缓起进入 RL_ACTIVE，确认定位对齐
./go2piper.sh run 1          # 定额抓取 1 件（多件可用 run 3，清场可用 run sweep）
./go2piper.sh park           # 确认趴稳空载后：柔速收纳机械臂 + 停止板端相机
./go2piper.sh down           # 按序停止后台服务与监看台，随后关闭电源与空开
```

查看状态与日志：
```bash
./go2piper.sh status         # 只读体检
./go2piper.sh logs           # 查看四路实时日志（Ctrl+B 后按 D 脱离）
./go2piper.sh rviz           # 单独重开 Domain 10 RViz 窗口
```

## 真机实测验证记录

- **三站 360° 巡检 + 统一四阶段返篮三物全自动闭环（2026-12-30，`open_trash_20261230_142758`）**
  - 命令：`./go2piper.sh run 3`
  - 结果：**3/3（废纸团、碗、香蕉）全部抓起并精准投入黄篮**，3 次统一四阶段返篮（几何捕获弧 + 连续视觉伺服 + 静止双帧微补）全部一次到位零撞篮，离篮倒退与径向脱困顺畅衔接。
- **无线 RL 开放世界三物全自动闭环验证（2026-12-26，`open_trash_20261226_223541`）**
  - 命令：`./go2piper.sh run 3`（无线 `v19 RL` 运控 + `Domain 10 / lo` 双域隔离 + `YOLOE-11m-seg` 5 类动态词表 + 板端 `grasp6dof`）
  - 结果：**3/3 全部抓取并精准投入黄篮，0 次失败重试**，总耗时 **7 分 24 秒**（`22:36:04` → `22:43:28`），全程最高电机温度 `35°C`，机械臂全程严格保持贴背平衡位：
    1. `T01` 废纸团（`crumpled paper ball`）：抓取耗时 `41.34s`，单轮总耗时 `99.63s`
    2. `T02` 碗（`bowl`）：抓取耗时 `35.45s`，单轮总耗时 `113.90s`
    3. `T03` 黄色立方体（`yellow cube`）：抓取耗时 `31.90s`，单轮总耗时 `111.59s`

## 离线单元测试

```bash
# 1. 全生命周期串联仿真 / 视觉地平面前景 / 巡检 / 返篮 / 多机路由 / 编排 / 监看台 / CLI
PYTHONPATH=integration:manipulation/piper_l:. /usr/bin/python3 -m pytest \
  integration/tests/test_depth_foreground_and_close_verify.py \
  integration/tests/test_multi_client_setup_and_routing.py \
  integration/tests/test_full_4obj_lifecycle_e2e.py \
  integration/tests/test_patrol_controller.py \
  integration/tests/test_basket_return_controller.py \
  integration/tests/test_rl_gate3_actions_and_mission.py \
  integration/tests/test_task_dashboard.py \
  integration/tests/test_patrol_waypoint_and_basket_filter.py \
  integration/tests/test_go2piper_cli.py \
  integration/open_trash/tests/test_open_trash_mission.py \
  integration/open_trash/tests/test_spatial_trash_memory.py \
  manipulation/piper_l/tests/test_go2_runtime.py \
  manipulation/piper_l/grasp_6dof/test_grasp_6dof.py -q

# 2. ROS 2 RL 桥接与起立联锁（需先 source 本机 setup_go2_nav.sh）
source scripts/load_local_env.sh && source "$GO2_SETUP"
PYTHONPATH="integration:manipulation/piper_l:.:${PYTHONPATH:-}" /usr/bin/python3 -m pytest \
  integration/tests/test_rl_gate1_bridge_and_localization.py -q
```

## 开发与协作流程

为保证 `main` 分支始终处于可安全上机运行的稳定状态，所有代码变更均通过 **分支 + Pull Request** 合入：

1. **创建功能分支**（禁止直接向 `main` 推送）：
   ```bash
   git checkout main && git pull
   git checkout -b feat/<功能简述>    # 或 fix/<问题简述>
   ```
2. **本地自检**：提交前按上方命令运行离线单元测试，并确认未修改受保护的 18 项标定哈希锁文件，也未提交 `.env.local`、个人路径硬编码、模型权重或运行日志。
3. **推送分支并提交 PR**：
   ```bash
   git push -u origin feat/<功能简述>
   ```
   在 GitHub 创建指向 `main` 的 Pull Request，按模板填写改动说明、安全核查与验证状态。
4. **自动检查与审批合并**：PR 会自动触发 GitHub Actions `offline-checks`（语法、18 项标定哈希锁与离线仿真回归）；CI 全绿并经仓库维护者 Review 批准后合入 `main`。
5. **稳定版本快照**：每次完成重要真机全流程验收后，建议在 `main` 上打发布标签（例如 `git tag -a v1.0-real-ok -m "..." && git push origin --tags`）以便随时回退。

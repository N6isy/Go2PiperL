# Go2 EDU (v19 RL) + PiPER-L 真机全流程操作手册（2026-12-25 M0–M4 工程落地板）

> **适用系统**：Unitree Go2 EDU（车载 XT30U 供电）+ Orin 扩展坞（无线 `192.168.123.117`，容器 `piper-l-runtime-20261117`）+ AgileX PiPER-L 六轴机械臂 + 双 RealSense D435i  
> **推荐入口**：仓库根目录单终端总控脚本 **`./go2piper.sh`**（把原 5～6 终端 12+ 条长命令集成至 1 个终端，内部使用 4 窗格 `tmux` 托管并带严格就绪门禁与日志留档）。  
> **核心工程特性（M0–M4 已合入）**：
> - **M0 安全架构**：板端 [run_grasp6dof_cycle.py](../manipulation/piper_l/grasp_6dof/run_grasp6dof_cycle.py) 与 [piper_basket_drop.py](../integration/piper_basket_drop.py) 全阶段异常原子收臂；`/go2_rl/stand_up` 服务端 + 客户端**双重机械臂贴背硬联锁**；机械臂未贴背时拒起立停机（`ARM_NOT_STOWED_SAFE_STOP`）；RL 隔离域 `lo / Domain 10` 零无线 DDS 穿透。
> - **M2 返篮快车道**：RL 模式下优先校验直线畅通（`--mode direct-return-basket`），畅通时一步转向 + 航向锁直奔黄篮 + 实时 `/scan` 防撞接视觉精停；遇障碍 (`exit 20`) 无缝回退 Nav2 绕障。
> - **M3 巡检快刹**：巡检目标 2 帧 3D 一致快锁 + 首帧近距预制动 + `/cmd_vel` 零速与 `/go2_rl/stop` 双通道瞬时急停。
> - **M4 监看台与 2D 战术地图**：`http://127.0.0.1:8765` 自动切入 RL 隔离域 (`--rl`)，支持 4× 抗锯齿 2D 游戏风战术小地图（巡检区、黄篮禁区光环、行驶轨迹、规划路径、68° 视野锥、实时激光与目标气泡）及顶栏 RL FSM/倾角/电压与 PiPER 贴背联锁徽章。
> - **统一机械臂位姿**：
>   - 行走/起立/携物贴背低惯量平衡折叠位：**`[0.0°, 61.0°, -6.0°, 0.0°, -50.0°, 0.0°]`**（与 18 个标定哈希锁严格一致，禁止擅自改回全零位）；
>   - 关机防砸靠稳收纳位（`park`）：**`[0.0°, 1.0°, -1.0°, 0.0°, 27.0°, 0.0°]`**。

---

## 0. 硬件上电与现场安全铁律（严禁运行中热合闸）

1. **断电核对连线**：在 **Go2 整机完全断电** 状态下，确认 XT30U、PiPER-L 电源 XT30、USB-CAN、双 RealSense 与无线网卡插紧；机械臂处于靠稳位、夹爪空载。
2. **预合直流空开**：在 Go2 断电状态下，**先将施耐德直流空开合至 ON**。
3. **随狗冷启动**：**再开启 Go2 整机电源冷启动**，让 Orin 扩展坞与 PiPER-L 随主电源同步上电（严禁在机械臂使能或运行中热合空开或硬重启整容器）。
4. **现场与急停就位**：
   - Go2 放在 `lab_full_v1` 标定起点，保持 **卧倒静止**，电量建议 **≥ 50%（空载 > 29V）**；
   - 黄色篮子放于标定区，目标垃圾摆放在巡检多边形内，行走/挥臂空间清空；
   - 开发机连入实验 Wi-Fi `Xiaomi_2E15`（开发机 `wlp4s0 = 192.168.123.111`，板端 `wlan0 = 192.168.123.117`）；
   - **遥控器全程握在手中**：RL 模式下 **`L2+B` 为硬急停（Damp）**、**`L2+X` 为 `2.0s` 缓趴（`SitDown`）**。

---

## 1. 日常标准操作流程（单终端 7 步极简版 —— 推荐主力）

在仓库根目录 `/home/liuzeqi/EAI/main/Go2_Codebase` 打开 **1 个终端**，按顺序执行即可：

### 步骤 1：开机系统准备（不动硬件）
```bash
cd /home/liuzeqi/EAI/main/Go2_Codebase
./go2piper.sh prepare
```
- 仅此处按提示输入一次板端 `lzq`（必要时本机）的 sudo 密码；
- 自动完成：UTC 时钟同步 + 清理冲突路由 + 无线转发/`can0` → 拉起板端双相机与监视 → 启动 M4 监看台。
- 浏览器打开纯只读监控页面：
  - **M4 任务监看台 & 2D 战术地图**：<http://127.0.0.1:8765>（任务期间勿关闭，它同时提供本机 `127.0.0.1:5606` 前视中继）
  - **腕相机直出**：<http://127.0.0.1:18866> ｜ **机械臂监视**：<http://127.0.0.1:18868>

### 步骤 2：机械臂使能回贴背平衡折叠位（会动臂）
> **前置确认**：Go2 **卧倒静止**、夹爪空载、机械臂未处于示教模式。
```bash
./go2piper.sh recover
```
- 自动检测当前后端模式，机械臂平顺归位至 **`[0.0°, 61.0°, -6.0°, 0.0°, -50.0°, 0.0°]`** + 张爪 `95.5 mm`。

### 步骤 3：一键拉起 RL 四联后台（自动替代原 T1–T4 四个终端）
```bash
./go2piper.sh up          # 默认弹出 RViz（无界面可加 --no-rviz）
```
- 在命名 `tmux` 会话 `go2piper_rl` 中按严格依赖与健康探针依次启动：
  1. **T1**：SSH 启动板端 500Hz `go2_rl_ctrl` (`v19`)；
  2. **T2**：开发机只读雷达双域中继（`Domain 0 -> TCP 19015 -> Domain 10 lo`），等待 `19015` 就绪；
  3. **T3**：开发机 RL UDP↔ROS2 桥接器（`Domain 10 / lo`），强等 `tel_fresh=true`；
  4. **T4**：`lab_full_v1` 纯定位（`use_rl_odom:=true`，纯净无 conda 环境根治 RViz GLX 报错）；
  5. 自动把 M4 监看台切入 `--rl`（`Domain 10 / lo`）隔离域。
- 随时只读体检：`./go2piper.sh status`
- 随时看 4 路同屏实时日志：`./go2piper.sh logs`（退出查看按 **`Ctrl+B` 再按 `D`**，不影响后台运行；完整日志同时落盘在 `/tmp/go2piper_rl_stack/latest/`）

### 步骤 4：通过 M0 贴背硬联锁缓起并核对地图对齐（会起身）
```bash
./go2piper.sh stand
```
- `/go2_rl/stand_up` 服务端自动强制核验 PiPER-L 贴背平衡位，通过后缓起进入 `RL_ACTIVE`（核对输出 `tilt_deg < 7°`）；
- 在 RViz 或监看台 2D 战术地图中确认**实时激光轮廓与 `lab_full_v1` 墙体完全重合**（若偏移，在 RViz 用 `2D Pose Estimate` 手动对齐一次）。
- *(随时原地安全缓趴：`./go2piper.sh lie`)*

### 步骤 5：启动开放世界自动捡垃圾任务（会行走与抓取）
> **建议节奏**：每次上机**先跑 `run 1` 单件定额彩排**，确认抓取、直线返篮与投篮全通后再跑 `run 3` 或 `run sweep`。
```bash
./go2piper.sh run 1       # 【首轮推荐】单件定额彩排（投篮后自动在篮前缓趴收工）
./go2piper.sh run 3       # 定额捡取 3 件开放世界垃圾
./go2piper.sh run sweep   # 全场清场模式（--target-count 0，巡检无剩余目标后自动安全缓趴）
```
- 若想做**卧倒正前方单件开放词汇抓测**（不启动行走）：
  ```bash
  ./go2piper.sh grasp "crumpled paper ball"               # 实抓（自动拉起/复用 :18875 YOLOE）
  ./go2piper.sh grasp "yellow cube" --hover-only          # 无接触悬停验落点
  ```

### 步骤 6：结束测试 —— 机械臂防砸收纳（`park`）
> **推荐顺序**：任务结束 Go2 已处于 RL `PASSIVE` 趴稳态（若还站着先执行 `./go2piper.sh lie`），**趁 RL 桥接在线直接 `park`**，可无缝通过卧倒安全门禁！
```bash
./go2piper.sh park
```
- 确认 Go2 处于 `PASSIVE` 且夹爪空载、非示教模式后，以 `8%` 柔速回正避线并收纳至防砸靠稳位 **`[0.0°, 1.0°, -1.0°, 0.0°, 27.0°, 0.0°]`**，同时停止板端相机服务。

### 步骤 7：按安全逆序关闭 RL 底座与监看台，再按顺序断电
```bash
./go2piper.sh down
```
- 若 Go2 仍站立会先自动 `lie` 缓趴确认 `PASSIVE` → 按安全逆序关闭 `T4(纯定位) -> T3(RL桥接) -> T2(雷达中继)` → 向 `T1(板端 500Hz RL)` 发单次 `SIGINT` 保护退出（等 `3.5s`）→ 停止监看台。
- **标准断电顺序（切勿颠倒）**：
  1. 先关闭 **Go2 整机电源**，待机身与 Orin 扩展坞完全熄灯断电；
  2. **再将施耐德直流空开拉至 OFF**。

*(如需退出 RL 并切回原厂 `SportMode`，直接执行 `./go2piper.sh stock`)*。

---

## 2. 备查：分终端手工启动与独立命令（深度排障时使用）

日常使用第 1 节 `./go2piper.sh` 即可；仅在单独排障某一环节时参考下表：

<details>
<summary>展开查看 T1–T4 分终端手工启动命令与断点续跑/闭集兼容命令</summary>

1. **T1（板端 500Hz RL 控制器）**：
   ```bash
   ssh -t -S none -o StrictHostKeyChecking=yes -o HostKeyAlias=192.168.123.18 lzq@192.168.123.117 \
     "cd /home/lzq/Project/go2_rl_deploy && bash scripts/run_rl_ctrl.sh"
   ```
2. **T2（开发机只读雷达双域中继 `Domain 0 -> Domain 10 lo`）**：
   ```bash
   cd /home/liuzeqi/EAI/main/Go2_Codebase && conda deactivate 2>/dev/null || true
   source /home/liuzeqi/EAI/go2/go2_ros2_nav/setup_go2_nav.sh
   /usr/bin/python3 integration/rl_utlidar_relay.py
   ```
3. **T3（开发机 `Domain 10 lo` RL UDP↔ROS2 桥接器）**：
   ```bash
   cd /home/liuzeqi/EAI/main/Go2_Codebase && conda deactivate 2>/dev/null || true
   source /home/liuzeqi/EAI/go2/go2_ros2_nav/setup_go2_nav.sh
   export UNITREE_NET_IFACE=lo ROS_DOMAIN_ID=10
   export CYCLONEDDS_URI="file:///home/liuzeqi/EAI/main/Go2_Codebase/integration/config/cyclonedds_local_lo.xml"
   /usr/bin/python3 integration/rl_locomotion_bridge.py --board-ip 192.168.123.117
   ```
4. **T4（开发机 `Domain 10 lo` `lab_full_v1` 纯定位）**：
   ```bash
   cd /home/liuzeqi/EAI/main/Go2_Codebase/integration && conda deactivate 2>/dev/null || true
   source /home/liuzeqi/EAI/go2/go2_ros2_nav/setup_go2_nav.sh
   export UNITREE_NET_IFACE=lo ROS_DOMAIN_ID=10
   export CYCLONEDDS_URI="file:///home/liuzeqi/EAI/main/Go2_Codebase/integration/config/cyclonedds_local_lo.xml"
   ros2 launch /home/liuzeqi/EAI/main/Go2_Codebase/integration/front_basket_localization.launch.py use_rl_odom:=true
   ```
5. **断点续跑**：
   ```bash
   bash integration/open_trash/run_open_trash_mission.sh \
     --resume-from /home/liuzeqi/EAI/main/Go2_Codebase/integration/logs/open_trash_<时间戳> \
     --motion-backend rl --execute --confirm OPEN_TRASH_MISSION
   ```
6. **闭集三物单抓（板端 `18870` 本地 TensorRT）**：
   ```bash
   cd /home/liuzeqi/EAI/main/Go2_Codebase/manipulation/piper_l
   GO2_MOTION_BACKEND=rl bash run_go2.sh start --transport wireless --fast-prepare \
     --grasp-backend grasp6dof --object yellow_cube --side front \
     --sdk-checked-waypoints --execute --confirm ATTENDED_GO2_PIPER
   ```
7. **仅使用原厂 `SportMode`（对照模式）**：
   先运行 `./go2piper.sh stock` 确保板端不在 RL 模式，再按 `Domain 0 / wlp4s0` 启动 `front_basket_localization.launch.py`（不加 `use_rl_odom:=true`），任务命令传 `--motion-backend sport`。

</details>

---

## 3. 真机高频故障与安全联锁速查表

| 现象 / 报错信息 | 根因说明 | 标准处置办法 |
| :--- | :--- | :--- |
| **`STAND_UP_BLOCKED: PiPER-L 未处于贴背平衡位`** | M0 双重起立机械臂硬联锁生效，防止机械臂展开时 Go2 起立摔坏真机 | 确认周围清空、Go2 卧倒静止后执行 `./go2piper.sh recover`，再用 `./go2piper.sh status` 核验贴背通过后再 `stand` |
| **`ARM_NOT_STOWED_SAFE_STOP`** | 抓取或投篮异常退出且自动收回失败，编排器拒绝起立并安全停机 | **保持 Go2 卧倒**，现场目视确认机械臂无卡阻与夹爪空载，执行 `./go2piper.sh recover` 收回贴背后排查本次抓取日志 |
| **`[BLOCKED] 当前 RL 底盘处于 PASSIVE`** | `fresh_lidar_cloud.py` 在 `PASSIVE` 卧倒态会冻结 `/scan`，导致定位与巡检无法读新激光 | 先执行 `./go2piper.sh stand` 进入 `RL_ACTIVE`，待 RViz 激光刷新对齐后再 `./go2piper.sh run` |
| **监看台 2D 战术地图一直显示“定位未就绪”** | 监看台跑在了旧的 `--wireless (Domain 0)` 域，收不到 `Domain 10 / lo` 的 `/map` 和 `/scan` | 执行 `bash integration/run_task_dashboard.sh --stop && bash integration/run_task_dashboard.sh --start --rl`（`./go2piper.sh up` 已自动处理） |
| **返篮日志打印 `exit 20` 后自动切 Nav2** | 正常现象！M2 直线返篮快车道检测到直线上存在障碍物或代价地图不可用，自动安全回退 Nav2 绕障 | 无需干预；若想强制关闭快车道可加环境变量 `GO2_RL_DIRECT_RETURN=0` |
| **返篮报 `exit 12` 或 `exit 13`** | M0 隔离退出码：`exit 12` = 投篮机械臂动作异常（已自动尝试收回）；`exit 13` = 篮前趴下失败（拒绝伸臂） | 查看对应轮次日志，核验机械臂贴背状态 (`./go2piper.sh status`) 后再继续 |
| **`go2-wireless.target failed` / `existing host route`** | `go2-trash-5g` 残留手工静态路由与托管路由租约冲突 | 直接重跑一次 `./go2piper.sh prepare`（内置自动清理） |
| **RL 下 `run_go2.sh` 报 `Go2状态新鲜: False`** | RL 已释放原厂 `/lf/sportmodestate`，手工跑 `run_go2.sh` 忘加 `GO2_MOTION_BACKEND=rl` | 改用 `./go2piper.sh recover` / `park` / `grasp`（会自动检测并注入 `GO2_MOTION_BACKEND=rl`） |
| **`park` / `recover` 报 `TEACHING_MODE`** | 曾手动按过腕部示教按钮未退出 | 双击机械臂示教键退出示教并确认使能后重试 |
| **`rviz2` 报 `Unable to create a suitable GLXContext`** | 终端继承了 `conda` 动态库冲突 | 使用 `./go2piper.sh up`（内置无 conda 纯净环境）或在纯净终端 `conda deactivate` 后启动 |

- **核心日志路径速查**：
  - `./go2piper.sh up` 四联后台实时日志：`/tmp/go2piper_rl_stack/latest/t{1..4}_*.log`
  - 开放世界任务账本与检测流：`integration/logs/open_trash_<时间戳>/mission_ledger.json`、`front_detector_state.json`
  - 板端 50Hz RL 飞行黑盒：板端 `/home/lzq/Project/go2_rl_deploy/logs/flight_real_*.csv`
  - 机械臂抓取日志：开发机 `manipulation/piper_l/output/go2_runtime/<时间戳>/`；板端 `/home/lzq/Project/piper_l_releases/20261117_01/repo/manipulation/piper_l/output/desktop_run_<时间戳>/`

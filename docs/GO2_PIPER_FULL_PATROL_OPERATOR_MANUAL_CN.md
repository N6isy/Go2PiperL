# Go2 + PiPER-L 真机操作手册

> **硬件配置**：Unitree Go2 EDU（车载 XT30U 供电）+ Orin 扩展坞（无线 `192.168.123.117`，容器 `piper-l-runtime-20261117`）+ AgileX PiPER-L 六轴机械臂 + 双 RealSense D435i  
> **控制入口**：仓库根目录脚本 `./go2piper.sh`  
> **监控页面**：任务监看台 <http://127.0.0.1:8765> ｜ 腕相机 <http://127.0.0.1:18866> ｜ 机械臂监视 <http://127.0.0.1:18868>  
> **机械臂标准位姿**：
> - 行走、起立与携物贴背平衡位：`[0.0°, 61.0°, -6.0°, 0.0°, -50.0°, 0.0°]`
> - 关机防砸靠稳收纳位（`park`）：`[0.0°, 1.0°, -1.0°, 0.0°, 27.0°, 0.0°]`

---

## 0. 上电与现场检查

1. **断电检查连线**：在 Go2 整机断电状态下，确认 XT30U、PiPER-L 电源、USB-CAN、双 RealSense 与无线网卡插紧，机械臂处于靠稳位、夹爪空载。
2. **合上空开**：在 Go2 断电状态下，先将施耐德直流空开合至 ON。
3. **整机冷启动**：开启 Go2 主电源，使 Orin 扩展坞与 PiPER-L 随主电源同步上电（严禁在机械臂使能或运行中热合空开或硬重启容器）。
4. **现场就位**：
   - Go2 放置在 `lab_full_v1` 标定起点并保持卧倒静止，电池电量建议 ≥ 50%（空载 > 29V）；
   - 黄色篮子置于标定区，目标物体摆放在巡检多边形内，行走与挥臂范围清空；
   - 开发机连接实验 Wi-Fi `Xiaomi_2E15`（自动探测本机动态 Wi-Fi IP，板端 `192.168.123.117`）；
   - 遥控器全程握在手中：RL 模式下 **`L2+B` 为硬急停（Damp）**、**`L2+X` 为 `2.0s` 缓趴（`SitDown`）**。

### 首次接入配置（新电脑执行一次即可）
- 若板端尚未启用全屋多机策略路由，先由已连通的开发机在板端开机后执行一次（开机自启，以后永久生效）：
  ```bash
  ./go2piper.sh board-net-setup --apply
  ```
- 任意新开发机克隆仓库并连上实验室 Wi-Fi 后，在仓库根目录执行一次：
  ```bash
  ./go2piper.sh setup
  ```
  按提示输入一次板端 `lzq` 登录密码，脚本将自动探测本机 Wi-Fi 网卡、动态 IP、ROS 2 与 Python 路径生成 `.env.local`，并完成 SSH 主机指纹与免密登录配置。

---

## 1. 标准运行流程

在仓库根目录打开终端，按顺序执行：

### 步骤 1：系统与通信准备（不移动硬件）
```bash
./go2piper.sh prepare
```
- 按提示输入板端 `lzq`（必要时本机）sudo 密码。
- 自动同步板端时钟、清理冲突路由、启动无线 DDS 转发与 `can0`，拉起板端双相机、机械臂监视与本机任务监看台（<http://127.0.0.1:8765>）。
- 任务运行期间请勿关闭监看台，其同时负责本机 `127.0.0.1:5606` 前视 RGB-D 中继。

### 步骤 2：机械臂归位至贴背平衡位
> 确认 Go2 卧倒静止、夹爪空载、机械臂未处于示教模式。
```bash
./go2piper.sh recover
```
- 机械臂使能并归位至 `[0.0°, 61.0°, -6.0°, 0.0°, -50.0°, 0.0°]`，夹爪张开至 `95.5 mm`。

### 步骤 3：启动 RL 运控与纯定位服务
```bash
./go2piper.sh up          # 默认启动 RViz；无界面运行可加 --no-rviz
```
- 在后台 `tmux` 会话 `go2piper_rl` 中依次启动并校验四路服务：
  1. `T1`：板端 500Hz `go2_rl_ctrl` 控制器；
  2. `T2`：开发机只读雷达双域中继（`Domain 0 -> TCP 19015 -> Domain 10 lo`）；
  3. `T3`：开发机 RL UDP↔ROS2 桥接器（`Domain 10 / lo`，等待 `tel_fresh=true`）；
  4. `T4`：`lab_full_v1` 纯定位（`use_rl_odom:=true`），并将监看台切换至 `--rl` 隔离域。
- 查看状态：`./go2piper.sh status`
- 查看四路实时日志：`./go2piper.sh logs`（退出查看按 `Ctrl+B` 再按 `D`，后台服务继续运行；日志文件保存在 `/tmp/go2piper_rl_stack/latest/`）
- 如 RViz 窗口意外关闭，单独重开：`./go2piper.sh rviz`（不影响运行中的定位与控制）

### 步骤 4：起立并核对定位
```bash
./go2piper.sh stand
```
- 起立前系统自动核验 PiPER-L 处于贴背平衡位，通过后缓起进入 `RL_ACTIVE`（核对 `tilt_deg < 7°`）。
- 在 RViz 或监看台地图中确认实时激光轮廓与 `lab_full_v1` 墙体重合；如有偏移，在 RViz 使用 `2D Pose Estimate` 对齐。
- 需要原地缓趴时执行：`./go2piper.sh lie`

### 步骤 5：运行抓取任务
```bash
./go2piper.sh run 1       # 定额抓取 1 件（投放后自动在篮前缓趴结束）
./go2piper.sh run 3       # 定额抓取 3 件
./go2piper.sh run sweep   # 全场清场模式（无剩余目标后自动缓趴结束）
```
- 返篮时优先进行直线路径无障碍校验（`direct-return-basket`），有障碍时自动切换 Nav2 绕障；巡检中发现合法目标触发双通道急停并进入靠近与抓取。
- 卧倒状态正前方单件抓取验证：
  ```bash
  ./go2piper.sh grasp "crumpled paper ball"
  ./go2piper.sh grasp "yellow cube" --hover-only
  ```

### 步骤 6：机械臂防砸收纳（`park`）
> 确认 Go2 已处于 `PASSIVE` 趴稳态（如仍站立先执行 `./go2piper.sh lie`）、夹爪空载且非示教模式。
```bash
./go2piper.sh park
```
- 机械臂以 `8%` 柔速回正避线并收纳至 `[0.0°, 1.0°, -1.0°, 0.0°, 27.0°, 0.0°]`，同时停止板端相机服务。

### 步骤 7：停止后台服务并断电
```bash
./go2piper.sh down
```
- 若 Go2 仍站立则先缓趴确认 `PASSIVE`，再按 `T4 -> T3 -> T2 -> T1` 顺序安全退出并停止监看台。
- **断电顺序**：
  1. 关闭 Go2 主电源，待机身与 Orin 扩展坞指示灯完全熄灭；
  2. 将施耐德直流空开拉至 OFF。

*(需要切回板端原厂 `SportMode` 时执行 `./go2piper.sh stock`)*。

---

## 2. 分项手工命令（排障备查）

<details>
<summary>展开查看分项启动、断点续跑与原厂 SportMode 命令</summary>

1. **板端 500Hz RL 控制器（T1）**：
   ```bash
   ssh -t -S none -o StrictHostKeyChecking=yes -o HostKeyAlias=192.168.123.18 lzq@192.168.123.117 \
     "cd /home/lzq/Project/go2_rl_deploy && bash scripts/run_rl_ctrl.sh"
   ```
2. **只读雷达双域中继（T2）**：
   ```bash
   cd /home/liuzeqi/EAI/main/Go2_Codebase && conda deactivate 2>/dev/null || true
   source /home/liuzeqi/EAI/go2/go2_ros2_nav/setup_go2_nav.sh
   /usr/bin/python3 integration/rl_utlidar_relay.py
   ```
3. **RL UDP↔ROS2 桥接器（T3）**：
   ```bash
   cd /home/liuzeqi/EAI/main/Go2_Codebase && conda deactivate 2>/dev/null || true
   source /home/liuzeqi/EAI/go2/go2_ros2_nav/setup_go2_nav.sh
   export UNITREE_NET_IFACE=lo ROS_DOMAIN_ID=10
   export CYCLONEDDS_URI="file:///home/liuzeqi/EAI/main/Go2_Codebase/integration/config/cyclonedds_local_lo.xml"
   /usr/bin/python3 integration/rl_locomotion_bridge.py --board-ip 192.168.123.117
   ```
4. **`lab_full_v1` 纯定位（T4）**：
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
6. **闭集三物单抓（板端 TensorRT）**：
   ```bash
   cd /home/liuzeqi/EAI/main/Go2_Codebase/manipulation/piper_l
   GO2_MOTION_BACKEND=rl bash run_go2.sh start --transport wireless --fast-prepare \
     --grasp-backend grasp6dof --object yellow_cube --side front \
     --sdk-checked-waypoints --execute --confirm ATTENDED_GO2_PIPER
   ```
7. **原厂 `SportMode` 后端**：
   先执行 `./go2piper.sh stock`，随后在 `Domain 0 / wlp4s0` 启动 `front_basket_localization.launch.py`（不带 `use_rl_odom:=true`），任务参数传 `--motion-backend sport`。

</details>

---

## 3. 常见故障与安全联锁排查

| 现象 / 报错信息 | 原因 | 处理方法 |
| :--- | :--- | :--- |
| **`STAND_UP_BLOCKED: PiPER-L 未处于贴背平衡位`** | 机械臂未贴背时触发起立联锁拦截 | 确认 Go2 卧倒静止与周围清空后执行 `./go2piper.sh recover`，再用 `./go2piper.sh status` 复核后起立 |
| **`ARM_NOT_STOWED_SAFE_STOP`** | 抓取或投篮异常退出且自动收回失败，编排器拒绝起立 | 保持 Go2 卧倒，目视确认机械臂无卡阻且夹爪空载后执行 `./go2piper.sh recover`，再查看抓取日志 |
| **`[BLOCKED] 当前 RL 底盘处于 PASSIVE`** | 卧倒状态下 `/scan` 冻结，无法进行定位与巡检 | 先执行 `./go2piper.sh stand` 进入 `RL_ACTIVE`，确认 RViz 激光刷新对齐后再运行任务 |
| **监看台地图显示“定位未就绪”** | 监看台未运行在 `--rl`（`Domain 10 / lo`）隔离域 | 执行 `bash integration/run_task_dashboard.sh --stop && bash integration/run_task_dashboard.sh --start --rl` |
| **返篮日志输出 `exit 20` 后转入 Nav2** | 直线返篮路径有障碍物或代价地图不可用，自动切换 Nav2 绕障 | 属正常回退逻辑；如需禁用直线快车道可设 `GO2_RL_DIRECT_RETURN=0` |
| **返篮报 `exit 12` 或 `exit 13`** | `exit 12` 为投篮机械臂动作异常；`exit 13` 为篮前趴下失败拒绝伸臂 | 查看对应轮次日志，并用 `./go2piper.sh status` 核对机械臂状态 |
| **`go2-wireless.target failed` / `existing host route`** | `go2-trash-5g` 存在冲突静态路由 | 重新执行 `./go2piper.sh prepare` 自动清理并恢复 |
| **`park` / `recover` 报 `TEACHING_MODE`** | 机械臂处于腕部示教模式 | 双击机械臂示教键退出示教并确认使能后重试 |
| **`rviz2` 报 `Unable to create a suitable GLXContext`** | 终端存在 `conda` 动态库冲突 | 使用 `./go2piper.sh up` 或在纯净终端 `conda deactivate` 后启动 |

- **日志目录**：
  - RL 四路后台日志：`/tmp/go2piper_rl_stack/latest/t{1..4}_*.log`
  - 开放世界任务账本：`integration/logs/open_trash_<时间戳>/mission_ledger.json`
  - 板端 50Hz RL 黑盒：板端 `/home/lzq/Project/go2_rl_deploy/logs/flight_real_*.csv`
  - 机械臂抓取日志：开发机 `manipulation/piper_l/output/go2_runtime/<时间戳>/`；板端 `/home/lzq/Project/piper_l_releases/20261117_01/repo/manipulation/piper_l/output/desktop_run_<时间戳>/`

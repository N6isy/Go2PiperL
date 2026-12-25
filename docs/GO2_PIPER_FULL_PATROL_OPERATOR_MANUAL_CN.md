# Go2 EDU + PiPER-L 真机全流程操作手册（2026-12-25 开放世界 + RL/Sport 双运控精进版）

> **适用系统**：Unitree Go2 EDU（车载 XT30U 供电）+ Orin 扩展坞（无线 `192.168.123.117` / 有线 `192.168.123.18`，容器 `piper-l-runtime-20261117`）+ PiPER-L 六轴机械臂 + 双 RealSense D435i  
> **双视觉引擎**：
> - **开放世界多物体（主力）**：开发机 `0.0.0.0:18875` 常驻 `YOLOE-11m-seg` 服务（前视 `/infer_front` + 腕视 `/infer_wrist` 单份显存共享）+ 板端 `grasp6dof --grasp-mode auto_geometry` 几何自适应抓取（实心 `solid_antipodal` / 薄壁容器 `rim_wall` 自动路由）
> - **闭集三物（向后兼容）**：统一模型 `go2_real_unified_yolo11m_seg.pt` + 板端 `127.0.0.1:18870` TensorRT FP16 引擎  
> **双运控后端**：
> - **RL 运控（`--motion-backend rl`）**：板端 500Hz C++ `go2_rl_ctrl` (`v19`) + 开发机 `rl_locomotion_bridge.py` (`UDP 19001/19002`，无线直连 `192.168.123.117`) + 纯定位 `use_rl_odom:=true`
> - **原厂运控（`--motion-backend sport`）**：Go2 原厂 `SportMode` + 纯定位默认 `use_rl_odom:=false`  
> **当前统一机械臂准备/携物位**：贴背低惯量平衡折叠位 **`[0.0°, 61.0°, -6.0°, 0.0°, -50.0°, 0.0°]`**（与板端 `12-22` RL 策略 `deploy.yaml` `stowed_arm_q_deg` 及双端 `fixed_carry.json` / `side_observation.json` / `go2_stationary_scene.json` 哈希锁严格一致）；关机防砸靠稳收纳位为 **`[0.0°, 1.0°, -1.0°, 0.0°, 27.0°, 0.0°]`**（`park`）。

---

## 0. 硬件上电与安全铁律（严禁运行中热合闸）

1. **断电核对连线**：在 **Go2 整机完全断电** 状态下，确认 XT30U、PiPER-L 电源 XT30、USB-CAN、双 RealSense 与无线网卡全部插紧；机械臂处于安全停放位、夹爪空载。
2. **预合直流空开**：在 Go2 断电状态下，**预先将施耐德直流空开合至 ON**。
3. **随狗冷启动**：**再开启 Go2 整机电源冷启动**，使 Orin 扩展坞与 PiPER-L 随主电源同步上电（严禁在机械臂使能或运行中热合空开或硬重启整容器）。
4. **现场摆放与急停就位**：
   - Go2 放置在 `lab_full_v1` 标定起点，保持 **卧倒静止**；
   - 黄色篮子放于标定区，目标垃圾摆放在巡检多边形内且行走/挥臂空间清空；
   - 开发机连接实验 Wi-Fi `Xiaomi_2E15`（开发机 `wlp4s0 = 192.168.123.111`，板端 `wlan0 = 192.168.123.117`）；
   - **遥控器全程握在手中**：RL 模式下 `L2+B` 为硬急停（Damp）、`L2+X` 为 `2.0s` 缓趴（`SitDown`）。

---

## 1. 每次开机基础准备（按顺序执行一次）

### 步骤 1.1：同步板端时钟、清理冲突路由、拉起无线 DDS 转发与 `can0`

```bash
cd /home/liuzeqi/EAI/main/Go2_Codebase/manipulation/piper_l
bash run_go2_host_prepare.sh --transport wireless
```

- 按提示输入板端 `lzq`（及必要时本机 `liuzeqi`）的 sudo 密码。
- 脚本会自动同步 UTC 时钟、清除 `go2-trash-5g` 上冲突的静态 `ipv4.routes`、启动 `go2-wireless.target`（主机路由 + `eth0` proxy ARP + 转发 + SPDP 发现中继）并将 `can0` 拉起至 `UP (1000000)`。
- 看到 **`HOST_PREPARED`** 与 **`两端系统准备完成；没有使能或移动机器人。`** 即表示成功。

### 步骤 1.2：启动板端双相机 (`:5601`/`:18866`)、监视 (`:18868`) 与本机中继总览 (`:5606`/`:8765`)

```bash
cd /home/liuzeqi/EAI/main/Go2_Codebase/manipulation/piper_l
bash run_go2.sh start --transport wireless
bash run_go2.sh status --transport wireless

cd /home/liuzeqi/EAI/main/Go2_Codebase/integration
bash run_task_dashboard.sh --start --wireless
```

确认 `板端：lzq@192.168.123.117｜可达：True` 且无 `[待完成]` 阻断项。只读监控页面：
- **任务总览（前视识别 + 腕相机 + 地图 + 温度）**：<http://127.0.0.1:8765>（同时提供本机 `127.0.0.1:5606` 前视 RGB-D 中继，**任务运行期间勿关闭**）
- **腕相机画面**：<http://127.0.0.1:18866>
- **机械臂与深度监视**：<http://127.0.0.1:18868>

### 步骤 1.3：机械臂一键使能回贴背平衡折叠位（`[0.0°, 61.0°, -6.0°, 0.0°, -50.0°, 0.0°]` + 张爪 `95.5 mm`）

> **前置检查**：确认 Go2 **卧倒静止**、夹爪空载（若正夹着物体请先单手托稳）、且机械臂**不处于示教模式**。*(建议在切入板端 `go2_rl_ctrl` 之前先完成本步；若已在 RL 模式下执行，需在命令前加 `GO2_MOTION_BACKEND=rl`)*。

```bash
cd /home/liuzeqi/EAI/main/Go2_Codebase/manipulation/piper_l
bash run_go2.sh recover --transport wireless --execute --confirm ATTENDED_GO2_PIPER
```

---

## 2. 选择底盘运控后端并启动 `lab_full_v1` 纯定位（二选一，严禁混跑！）

> **最高危警告**：**RL 运控（模式 B）** 与 **原厂 `SportMode`（模式 A）** 绝不能混发指令！一旦启用模式 B，所有后续命令均须保持 `--motion-backend rl`（或 `GO2_MOTION_BACKEND=rl`），纯定位必须带 `use_rl_odom:=true`。

### 模式 B（当前主力）：`v19 RL` 运控后端 + `use_rl_odom:=true` 纯定位

1. **【终端 T1 —— 板端 C++ 500Hz RL 控制器】**（确保 Go2 当前已趴地 `calf <= -2.15 rad`）：
   ```bash
   ssh -t -S none -o StrictHostKeyChecking=yes -o HostKeyAlias=192.168.123.18 lzq@192.168.123.117 \
     "cd /home/lzq/Project/go2_rl_deploy && bash scripts/run_rl_ctrl.sh"
   ```
   - 正常启动会打印：`[INIT] 原厂运控已释放 ... 进入 PASSIVE(Damp) 待命态。L2+A 缓起 | START 切RL | L2+X 缓趴 | L2+B 急停。`
   - **安全退出规则**：在 T1 按 **一次 `Ctrl+C`** 会自动触发 `2.0s SitDown` 缓趴保护机械臂后再退出（双击 `Ctrl+C` 则立即 Damp）。

2. **【终端 T2 —— 开发机只读雷达双域中继 `Domain 0 -> Domain 10 (lo)`】**（**唯一**可见于 Go2 主控板的开发机节点，彻底隔绝 Nav2 12 节点 SPDP 发现风暴！）：
   ```bash
   cd /home/liuzeqi/EAI/main/Go2_Codebase
   conda deactivate 2>/dev/null || true
   source /home/liuzeqi/EAI/go2/go2_ros2_nav/setup_go2_nav.sh
   /usr/bin/python3 integration/rl_utlidar_relay.py
   ```
   - 正常启动会打印：`[UTLIDAR-RELAY] READY: /utlidar/cloud Domain 0 (wireless) -> tcp://127.0.0.1:19015 -> Domain 10 (lo only)`。

3. **【终端 T3 —— 开发机本机回环域 `Domain 10` 启动 RL ROS2↔UDP 桥接器】**（无线直连 `192.168.123.117`）：
   ```bash
   cd /home/liuzeqi/EAI/main/Go2_Codebase
   conda deactivate 2>/dev/null || true
   source /home/liuzeqi/EAI/go2/go2_ros2_nav/setup_go2_nav.sh
   export UNITREE_NET_IFACE=lo ROS_DOMAIN_ID=10
   export CYCLONEDDS_URI="file:///home/liuzeqi/EAI/main/Go2_Codebase/integration/config/cyclonedds_local_lo.xml"
   /usr/bin/python3 integration/rl_locomotion_bridge.py --board-ip 192.168.123.117
   ```
   - 只读验通（可在另一终端执行）：`/usr/bin/python3 integration/rl_locomotion_bridge.py --cli status`，确认 `"tel_fresh":true`、`"fsm_name":"PASSIVE"`、`"prone_verified":true`。

4. **【终端 T4 —— 开发机本机回环域 `Domain 10` 启动 `lab_full_v1` 纯定位（必须传 `use_rl_odom:=true`！）】**：
   ```bash
   cd /home/liuzeqi/EAI/main/Go2_Codebase/integration
   conda deactivate 2>/dev/null || true
   source /home/liuzeqi/EAI/go2/go2_ros2_nav/setup_go2_nav.sh
   export UNITREE_NET_IFACE=lo ROS_DOMAIN_ID=10
   export CYCLONEDDS_URI="file:///home/liuzeqi/EAI/main/Go2_Codebase/integration/config/cyclonedds_local_lo.xml"
   ros2 launch /home/liuzeqi/EAI/main/Go2_Codebase/integration/front_basket_localization.launch.py use_rl_odom:=true
   ```
   - 在弹出的 RViz 中核对 **实时激光点云与 `lab_full_v1` 墙体完全重合**（若偏移，用工具栏 `2D Pose Estimate` 手动对齐；若无需 GUI 窗口可追加 `use_rviz:=false`）。

> **如何从 RL 模式切回原厂 `SportMode`**：
> 先确认 Go2 已缓趴到位，在 **T4（纯定位）、T3（RL 桥接）、T2（雷达中继）** 依次按 `Ctrl+C` 停止，再执行下述一键恢复脚本（若 `go2_rl_ctrl` 仍在跑会先发 `SIGTERM` 缓趴 3 秒，再 `select-normal` 恢复原厂运控）：
> ```bash
> ssh -t -S none -o StrictHostKeyChecking=yes -o HostKeyAlias=192.168.123.18 lzq@192.168.123.117 \
>   "cd /home/lzq/Project/go2_rl_deploy && bash scripts/switch_to_stock_sportmode.sh"
> ```

---

### 模式 A（稳态对照）：原厂 `SportMode` 后端 + 默认纯定位

- 确保板端未运行 `go2_rl_ctrl`（若跑过 RL，先执行上方 `switch_to_stock_sportmode.sh`）；
- 无需开启 T1/T2/T3，直接在纯净系统终端启动默认纯定位：
  ```bash
  cd /home/liuzeqi/EAI/main/Go2_Codebase/integration
  conda deactivate 2>/dev/null || true
  source /home/liuzeqi/EAI/go2/go2_ros2_nav/setup_go2_nav.sh
  export UNITREE_NET_IFACE=wlp4s0 ROS_DOMAIN_ID=0
  export CYCLONEDDS_URI="file:///home/liuzeqi/EAI/main/Go2_Codebase/integration/config/cyclonedds_wireless.xml"
  ros2 launch /home/liuzeqi/EAI/main/Go2_Codebase/integration/front_basket_localization.launch.py
  ```

---

## 3. 分阶段上机验证与任务启动 SOP（严禁跳级盲跑！）

### 阶段 3.1：零行走站/趴退出演练（RL 模式上机首检必做）

在跑自动行走前，先在原地验证一次 RL 缓起 → 站稳（核对 `tilt < 7°`）→ 安全缓趴双重确认：

```bash
cd /home/liuzeqi/EAI/main/Go2_Codebase
conda deactivate 2>/dev/null || true
source /home/liuzeqi/EAI/go2/go2_ros2_nav/setup_go2_nav.sh
export UNITREE_NET_IFACE=lo ROS_DOMAIN_ID=10
export CYCLONEDDS_URI="file:///home/liuzeqi/EAI/main/Go2_Codebase/integration/config/cyclonedds_local_lo.xml"

/usr/bin/python3 integration/rl_locomotion_bridge.py --cli stand
/usr/bin/python3 integration/rl_locomotion_bridge.py --cli status
/usr/bin/python3 integration/rl_locomotion_bridge.py --cli lie
```
*(原厂 Sport 模式对应命令为：`bash integration/go2_posture.sh stand` / `status` / `lie`)*。

### 阶段 3.2：卧倒正前方单件抓取独立验收（开放词汇 / 闭集三物）

> **注意**：若当前已处于 **RL 模式**（原厂 `sportmodestate` 已释放），运行 `run_go2.sh` 时**必须在命令前加 `GO2_MOTION_BACKEND=rl`**，以启用 RL `PASSIVE` + 四小腿角双重趴稳门禁；原厂 Sport 模式下不加该环境变量。

1. **开放词汇任意目标单抓（`dev_yoloe` + `auto_geometry`）**：
   ```bash
   # 先确认本机 18875 YOLOE 服务已就绪（未启动则在独立终端拉起）：
   curl -sf http://127.0.0.1:18875/health || \
     /home/liuzeqi/miniconda3/envs/isaaclab/bin/python /home/liuzeqi/EAI/main/Go2_Codebase/vision/open_vocab_yoloe_server.py \
       --config /home/liuzeqi/EAI/main/Go2_Codebase/vision/config/open_trash_prompts.yaml --host 0.0.0.0 --port 18875

   # RL 模式下单抓示例（如 crumpled paper ball / banana / plastic bottle / paper cup）：
   cd /home/liuzeqi/EAI/main/Go2_Codebase/manipulation/piper_l
   GO2_MOTION_BACKEND=rl bash run_go2.sh start --transport wireless --fast-prepare \
     --grasp-backend grasp6dof --grasp-mode auto_geometry \
     --vision-backend dev_yoloe --vision-url http://192.168.123.111:18875/infer_wrist \
     --target-prompt "crumpled paper ball" --object crumpled_paper_ball \
     --side front --sdk-checked-waypoints --execute --confirm ATTENDED_GO2_PIPER
   ```
   *(如需无接触悬停验证落点，追加 `--hover-only`；抓完取物前单手托稳物体，运行 `[GO2_MOTION_BACKEND=rl] bash run_go2.sh recover --transport wireless --execute --confirm ATTENDED_GO2_PIPER`)*。

2. **闭集三物单抓（板端 `18870` 本地 TensorRT，~40s 柔速版）**：
   ```bash
   cd /home/liuzeqi/EAI/main/Go2_Codebase/manipulation/piper_l
   # --object 可选 yellow_cube / bowl / zucchini（原厂 Sport 模式去掉开头 GO2_MOTION_BACKEND=rl）
   GO2_MOTION_BACKEND=rl bash run_go2.sh start --transport wireless --fast-prepare \
     --grasp-backend grasp6dof --object yellow_cube --side front \
     --sdk-checked-waypoints --execute --confirm ATTENDED_GO2_PIPER
   ```

### 阶段 3.3：开放世界多物体自动捡垃圾全流程（`run_open_trash_mission.sh`）

> **脚本自检链（2026-12-25 已加固）**：脚本会自动清理残留 `front_yoloe_detector.py` → 自动核验并拉起板端 `:5601` 与本机 `:5606` 中继 → 自动检查/拉起本机 `:18875` YOLOE 服务 → 强验 `camera_ok=true` → 强验 RL 桥接遥测新鲜且非 `ESTOP` + 电机温度 `<65°C` + 地图定位 + 机械臂贴背折叠位 → 跳过后台空间记忆线程（**直巡检模式：看到目标直接靠近抓取**）。  
> **RL 模式前置条件（必做！）**：
> 1. 电池电量建议 **≥ 50%（空载 > 29V）**，避免低电量发力瞬间跌破 `24.5V` 软保护触发缓趴；
> 2. 因 `fresh_lidar_cloud.py` 在 `PASSIVE (fsm=0)` 下会冻结 `/scan`，**运行 `run_open_trash_mission.sh` 前须先让狗起身进入 `RL_ACTIVE`**：
>    ```bash
>    /usr/bin/python3 integration/rl_locomotion_bridge.py --cli stand
>    ```
>    确认 `RViz` 激光点云实时刷新且与墙体对齐后，再执行下列任务命令。  
> **建议节奏**：**先跑 `--target-count 1` 单件定额彩排**，稳通后再跑多件定额或清场！

```bash
cd /home/liuzeqi/EAI/main/Go2_Codebase

# 1) 【首轮必做】单件定额受控彩排（捡满 1 件投篮后自动在篮前趴下收工）
bash integration/open_trash/run_open_trash_mission.sh \
  --motion-backend rl \
  --target-count 1 \
  --execute --confirm OPEN_TRASH_MISSION

# 2) 多物体定额模式（例如定额捡取 3 件）
bash integration/open_trash/run_open_trash_mission.sh \
  --motion-backend rl \
  --target-count 3 \
  --execute --confirm OPEN_TRASH_MISSION

# 3) 场地清场模式（--target-count 0：巡检无剩余目标后自动触发安全缓趴早停）
bash integration/open_trash/run_open_trash_mission.sh \
  --motion-backend rl \
  --target-count 0 \
  --execute --confirm OPEN_TRASH_MISSION

# 4) 断点续跑（从中断的 run_dir 恢复空间记忆与已计件账本）
bash integration/open_trash/run_open_trash_mission.sh \
  --resume-from /home/liuzeqi/EAI/main/Go2_Codebase/integration/logs/open_trash_<时间戳> \
  --motion-backend rl \
  --execute --confirm OPEN_TRASH_MISSION
```
*(若使用原厂 `SportMode` 后端：按第 2 节模式 A 启动定位，并将上述 `--motion-backend rl` 改为 `--motion-backend sport`)*。

### 阶段 3.4（保留兼容）：传统闭集三物巡检全流程（仅原厂 `SportMode` 基线）

```bash
cd /home/liuzeqi/EAI/main/Go2_Codebase
bash integration/run_piper_three_object_mission.sh \
  --execute --confirm PIPER_THREE_OBJECT_MISSION \
  --patrol-mode waypoint \
  --grasp-backend grasp6dof \
  --classes yellow_cube,zucchini,bowl
```

---

## 4. 结束测试、防砸收纳（`park`）与标准断电关机顺序

1. **停止任务与定位**：
   - 在任务终端按 `Ctrl+C`；
   - 若为 **RL 模式**：先确认 Go2 已缓趴到位（可运行 `/usr/bin/python3 integration/rl_locomotion_bridge.py --cli lie`），随后在 **T4（纯定位）、T3（RL 桥接）、T2（雷达中继）、T1（板端 `go2_rl_ctrl`，单击 `Ctrl+C`）** 依次正常退出；若为原厂模式，运行 `bash integration/go2_posture.sh lie` 确保 Go2 趴卧，再退出纯定位终端。
2. **机械臂一键轻柔防砸收纳（`park`）**：
   - 确认夹爪空载、机械臂处于使能态（非示教模式）：
   ```bash
   cd /home/liuzeqi/EAI/main/Go2_Codebase/manipulation/piper_l
   # 若刚退完 go2_rl_ctrl 尚未恢复原厂 sport，先执行 switch_to_stock_sportmode.sh；或仍在 RL 桥接存活时加 GO2_MOTION_BACKEND=rl
   bash run_go2.sh park --transport wireless --execute --confirm ATTENDED_GO2_PIPER
   ```
   - 机械臂会先回正 `J1/J4/J6 → 0°` 并抬腕 `J5 → +27.0°` 避开扩展坞与线束，再以 `8%` 柔速放到限位内侧安全靠实位 **`[0.0°, 1.0°, -1.0°, 0.0°, 27.0°, 0.0°]`** 并保持使能等待关机（断电不再下砸）。
3. **停止网页总览与板端相机服务**：
   ```bash
   cd /home/liuzeqi/EAI/main/Go2_Codebase/integration
   bash run_task_dashboard.sh --stop
   cd /home/liuzeqi/EAI/main/Go2_Codebase/manipulation/piper_l
   bash run_go2.sh stop --transport wireless
   ```
4. **安全断电（先关 Go2，再拉断空开）**：
   - 先正常关闭 **Go2 整机电源**，待整机与 Orin 扩展坞完全熄灯断电；
   - **再将施耐德直流空开拉至 OFF**（任何时候插拔电源线前必须确保空开为 OFF）。

---

## 5. 真机高频故障排查速查表

| 现象 / 报错信息 | 根因说明 | 标准处置办法 |
| :--- | :--- | :--- |
| **`go2-wireless.target failed` / `existing host route`** | `go2-trash-5g` 残留手工静态 `ipv4.routes` 与托管 `routing_lease.py` 冲突，导致 proxy ARP / SPDP / `can0` 未启动 | 已在 `prepare_go2_host.sh` 内置自动清理；直接重跑一次 `bash run_go2_host_prepare.sh --transport wireless` 即可全部拉通 |
| **`front_detector_state.json` 报 `[Errno 111] Connection refused`** | 板端 `:5601` 推流或本机 `:5606` (`task_dashboard.py`) 中继未启动或中途被关 | 运行 `bash manipulation/piper_l/run_go2.sh start --transport wireless` 与 `bash integration/run_task_dashboard.sh --start --wireless`，再用 `python3 integration/wait_front_rgbd_ready.py` 验通 |
| **RL 模式下 `RL 运控桥接遥测未就绪` 或板端 `nonzero_cmd=0`** | 板端 `run_rl_ctrl.sh` 未启动，或 `rl_locomotion_bridge.py` 误用了有线 `.18` IP 导致无线不通 | 确认 T1 板端 `run_rl_ctrl.sh` 在跑，T2 显式使用 `--board-ip 192.168.123.117`，并用 `--cli status` 确认 `tel_fresh: true` |
| **RL 模式下 `run_go2.sh` 报 `Go2状态新鲜: False` 或静止检查未过** | RL 模式已释放原厂 `/lf/sportmodestate`，未传 `GO2_MOTION_BACKEND=rl` 会去等原厂话题 | 确认 Go2 处于 RL `PASSIVE` 趴稳态、T2 桥接在线，并在 `run_go2.sh` 前加 `GO2_MOTION_BACKEND=rl` |
| **Nav2 报 `Lookup would require extrapolation into the future (odom->map)`** | ① RL 定位忘加 `use_rl_odom:=true` 引发双 TF 打架；或 ② 无线转发/雷达短暂断流导致 `slam_toolbox` 停更 | ① RL 模式重启定位务必带 `use_rl_odom:=true`；② 运行 `bash run_go2.sh diagnose --transport wireless --seconds 10` 检查点云连续性 |
| **`Failed to find a free participant index for domain 0`** | 本机残留过多未退出的 ROS 2 / CycloneDDS 进程占满 Domain 0 槽位 | 清理多余残留进程：`ps aux \| grep -E 'ros2\|rviz2\|go2_runtime_observer\|front_yoloe'` 后重试 |
| **`rviz2` 报 `Unable to create a suitable GLXContext`** | 终端继承了 `conda` 动态库环境冲突 | 新开系统纯净终端，先 `conda deactivate` 再 `source setup_go2_nav.sh`（无窗口可加 `use_rviz:=false`） |
| **`park` / `recover` 报 `TEACHING_MODE`（示教模式）** | 手动按过腕部示教按钮未退出 | 双击机械臂示教键退出示教并重新使能后再执行命令 |
| **RL 模式下启动 Nav2 时机身“后坐蓄力再往前弹射”** | Nav2 12 个节点在 `Domain 0` 启动时，发现风暴经 `spdp_discovery_relay.py` 组播灌入 Go2 主控板 `192.168.123.161`，阻塞 `rt/lowcmd`；且异常切 `SIT_DOWN` 旧版用 `q_cmd_now` 作起点 | 已三层根治：① 板端 `cyclonedds_go2_wired.xml` 单播隔离 + `go2_rl_ctrl.cpp` 改用 `q_leg` 缓趴；② **开发机双域物理隔离（`T2: rl_utlidar_relay.py` 独占 `Domain 0` 只读 `/utlidar/cloud`，`T3/T4/Nav2` 全在 `Domain 10 / lo`）**，必须按第 2 节模式 B 启动 |
| **RL 模式下 `check_return_localization.py` 报未就绪 / RViz 不刷新** | `fresh_lidar_cloud.py` 在 `PASSIVE (fsm=0)` 时主动冻结 `/scan` | 先运行 `/usr/bin/python3 integration/rl_locomotion_bridge.py --cli stand` 起身进入 `RL_ACTIVE`，待 RViz 点云刷新对齐后再启动任务 |

- **核心日志路径速查**：
  - 开放世界任务日志与账本：`integration/logs/open_trash_<时间戳>/mission_ledger.json`、`trash_memory.json`、`front_detector_state.json`
  - 板端 RL 50Hz 黑盒飞行记录：板端 `/home/lzq/Project/go2_rl_deploy/logs/flight_real_*.csv`
  - 开发机/板端机械臂抓取日志：本机 `manipulation/piper_l/output/go2_runtime/<时间戳>/`；板端 `/home/lzq/Project/piper_l_releases/20261117_01/repo/manipulation/piper_l/output/desktop_run_<时间戳>/`

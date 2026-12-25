# Go2 EDU + PiPER-L 现场测试操作手册（6-DoF 快抓 + 车载供电 + 防砸收纳版）

> **更新日期**：2026-12-15　**对应板端容器**：`piper-l-runtime-20261117`　**适用平台**：Go2 EDU（车载 XT30U 供电）+ PiPER-L + 双 RealSense D435i  
> **核心目标**：基于 `grasp6dof`（板端单帧 6-DoF 点云抓取 + P1 常驻 MoveIt + P2 预检缓存）与统一单模型 `go2_real_unified_yolo11m_seg.pt` + 18870 TensorRT FP16 引擎，在保持 **`steady` 轻柔稳重动作** 的前提下，将 Go2 卧倒正前方单次抓取压至 **~40 秒级**，并支持关机前一键防掉落收纳 **`park`**。

---

## 1. 硬件上电与现场准备（严禁运行中热合闸）

> **车载供电标准上电顺序**：
> 1. **断电检查接线**：在 **Go2 整机完全断电** 状态下，确认 Go2 XT30U、PiPER-L 电源 XT30、USB-CAN、双 RealSense 与无线网卡线缆全部插紧；确认机械臂处于安全停放姿态、夹爪空载、作业区及线缆路径清空。
> 2. **预合直流空开**：在 Go2 断电状态下，**预先将施耐德直流空开合至 ON**。
> 3. **随狗冷启动**：**再开启 Go2 整机电源冷启动**，使 Orin 扩展坞与 PiPER-L 随主电源同步上电。
> 4. **确认姿态与网络**：保持 Go2 处于 **卧倒静止** 状态；开发机 Wi-Fi 连接 `Xiaomi_2E15`（开发机 IPv4 为 `192.168.123.111`，板端为 `192.168.123.117`）。

---

## 2. 完整三物体抓取标准操作流程（开发机终端按顺序执行）

### 步骤 1：同步板端时钟、无线与 CAN（每次开机后执行一次）

```bash
cd /home/liuzeqi/EAI/main/Go2_Codebase/manipulation/piper_l
bash run_go2_host_prepare.sh --transport wireless
```

- 按终端提示输入板端 `lzq` 与开发机 `liuzeqi` 的 sudo 密码。
- 正常输出 `HOST_PREPARED`、板端地址 `.117`、`can0` 为 `UP`（1 Mbps）。此步骤**不使能、不移动机械臂**。

### 步骤 2：启动板端相机/监视隧道并核对状态

```bash
cd /home/liuzeqi/EAI/main/Go2_Codebase/manipulation/piper_l
bash run_go2.sh start --transport wireless
bash run_go2.sh status --transport wireless
```

确认输出满足：
- `板端：lzq@192.168.123.117｜可达：True` 且无 `[待完成]` 阻断项；
- 浏览器可查看腕相机 <http://127.0.0.1:18866> 与任务监视 <http://127.0.0.1:18868>。

### 步骤 3：通用一键安全回贴背位与夹爪准备（开机起臂 / 任意异常 / 换物前通用）

```bash
cd /home/liuzeqi/EAI/main/Go2_Codebase/manipulation/piper_l
bash run_go2.sh recover --transport wireless --execute --confirm ATTENDED_GO2_PIPER
```

> **适用场景（无需断电重启）**：
> - **从关机收纳位 (`park`) 恢复 / 刚上电 / 重力微垂越限**：自动使能并防碰撞抬回当前哈希锁与 RL `deploy.yaml` 对齐的**贴背平衡折叠位 `[0.0°, 61.0°, -6.0°, 0.0°, -50.0°, 0.0°]`**，张爪至 `95.5 mm`。*(若此前进入过示教模式，须先退出示教并重新使能；若底盘当前处于 `go2_rl_ctrl` RL 模式，命令前需加 `GO2_MOTION_BACKEND=rl`)*。
> - **上一轮抓完物体停在贴背携物位**：**一只手在下方托住夹爪上的物体**，另一只手运行本命令，机械臂确认贴背位后自动张爪 `95.5 mm`，接住取走物体即可直接进入下一轮测试。

---

### 步骤 4：Go2 卧倒正前方（`--side front`）三类物体抓取（`grasp6dof` 40 秒版）

> **核心特性说明**：
> - `--fast-prepare`：P2 缓存模式。当隧道健康、本地 7 个哈希锁未变且 30 分钟内已通过完整 `readiness`（`.fast_readiness_cache.json`）时，自动跳过重复 SSH 探针并缩短静止观测窗口，外部预检压至 ~2.6s。
> - `--grasp-backend grasp6dof`：启用贴背签名缓存起手轨 + `18870` TRT 单帧 6-DoF 求解 + P1 常驻 MoveIt 热审（`/tmp/piper_moveit51_shared`）+ 近距 1 帧细校验 + 闭环防空抓校验。默认采用 **`steady` 轻柔稳重档**（不靠猛甩臂抢时间）。
> - 如需切换左右侧抓，将 `--side front` 改为 `--side left` 或 `--side right`；如需回退旧 17 步 `legacy`（~3 分钟），删掉 `--grasp-backend grasp6dof` 即可。

#### 4.1 抓取黄色方块（`yellow_cube`，正前方，全幅 960）

```bash
cd /home/liuzeqi/EAI/main/Go2_Codebase/manipulation/piper_l
bash run_go2.sh start --transport wireless --fast-prepare --grasp-backend grasp6dof \
  --object yellow_cube --side front --sdk-checked-waypoints --execute --confirm ATTENDED_GO2_PIPER
```

#### 4.2 抓取碗（`bowl`，正前方，全幅 640）

```bash
cd /home/liuzeqi/EAI/main/Go2_Codebase/manipulation/piper_l
bash run_go2.sh start --transport wireless --fast-prepare --grasp-backend grasp6dof \
  --object bowl --side front --sdk-checked-waypoints --execute --confirm ATTENDED_GO2_PIPER
```

#### 4.3 抓取西葫芦（`zucchini`，正前方，全幅 960）

```bash
cd /home/liuzeqi/EAI/main/Go2_Codebase/manipulation/piper_l
bash run_go2.sh start --transport wireless --fast-prepare --grasp-backend grasp6dof \
  --object zucchini --side front --sdk-checked-waypoints --execute --confirm ATTENDED_GO2_PIPER
```

#### 4.4 无接触安全悬停试探（`--hover-only`，不碰物体、不闭爪）

```bash
cd /home/liuzeqi/EAI/main/Go2_Codebase/manipulation/piper_l
bash run_go2.sh start --transport wireless --fast-prepare --grasp-backend grasp6dof --hover-only \
  --object yellow_cube --side front --sdk-checked-waypoints --execute --confirm ATTENDED_GO2_PIPER
```

#### 4.5 开放词汇任意目标单抓（`dev_yoloe` + `auto_geometry`）

先确保开发机 `18875` `open_vocab_yoloe_server.py` 已在线（`curl -sf http://127.0.0.1:18875/health`），即可直接测试任意开放词汇垃圾（如废纸团、香蕉、水瓶、纸杯；若底盘在 RL 模式下，在命令前加 `GO2_MOTION_BACKEND=rl`）：

```bash
cd /home/liuzeqi/EAI/main/Go2_Codebase/manipulation/piper_l
bash run_go2.sh start --transport wireless --fast-prepare \
  --grasp-backend grasp6dof --grasp-mode auto_geometry \
  --vision-backend dev_yoloe --vision-url http://192.168.123.111:18875/infer_wrist \
  --target-prompt "crumpled paper ball" --object crumpled_paper_ball \
  --side front --sdk-checked-waypoints --execute --confirm ATTENDED_GO2_PIPER
```

> **三物体连续测试标准闭环**：
> `摆好物体 1 → 执行 4.x grasp6dof 抓取 → 保持夹持回贴背位 → 单手托物执行步骤 3（recover）取走物体 → 摆好物体 2 → 执行下一轮 4.x`

---

### 步骤 5：关机防砸靠稳收纳（`park`）与标准断电顺序

1. **确认夹爪空载 & 非示教态**：若仍持物先执行步骤 3 取走物体；若按过示教键先退出示教并重新使能。
2. **执行一键轻柔靠稳收纳（`park`）**：
   ```bash
   cd /home/liuzeqi/EAI/main/Go2_Codebase/manipulation/piper_l
   bash run_go2.sh park --transport wireless --execute --confirm ATTENDED_GO2_PIPER
   ```
   - 机械臂会先回正 `J1/J4/J6 → 0°` 并抬腕 `J5 → +27.0°` 避开扩展坞与线束，再以 `8%` 柔速放到限位内侧安全靠实位 **`[0.0°, 1.0°, -1.0°, 0.0°, 27.0°, 0.0°]`** 并**保持使能**等待断电，直接关电源不再猛砸机身。
   - *(注：`park` 已通过双端单测与 `py_compile`，首次实机使用建议轻看护确认靠稳姿态；下次开机后再跑步骤 3 的 `recover` 即可抬回贴背准备位)*。
3. **停止板端采集与监视服务**：
   ```bash
   cd /home/liuzeqi/EAI/main/Go2_Codebase/manipulation/piper_l
   bash run_go2.sh stop --transport wireless
   ```
4. **先关 Go2，再拉断空开**：
   - 先正常关闭 **Go2 整机电源**，待整机与 Orin 扩展坞完全断电；
   - **再将施耐德直流空开拉至 OFF**（任何时候插拔 XT30U / 机械臂电源线前必须确认空开为 OFF）。

---

## 3. 成功判定与现场核对项

终端正常退出（参考用时：`grasp6dof` 约 **33–55 秒**，含外部预检总计约 **40–60 秒**；旧 `legacy` 17 步约 3 分钟）且打印：
- `6-DoF 单帧一步抓取、抬升并收回贴背完成，保持夹持与使能。`（或 `[完成] 贴背快检直达粗观察、6-DoF点云求解、MoveIt终审与分段提速抓取收回`）
- `[总用时] ...`

现场人工确认三点：
1. 物体是否被稳定夹起并完全离桌；
2. 携物收回过程中物体是否明显下滑或脱落；
3. 到达贴背携物位后机械臂是否保持使能且夹爪继续紧夹。

---

## 4. 关键参数与安全底线速查（`grasp6dof` 默认 `steady` 配置）

- **默认优雅稳重速度表（`steady`）**：
  - `fold_to_obs = 14%`（贴背展开到粗观察）
  - `approach = 8%`（粗观察直达近距黄金位）
  - `fine_align = 6%`（近距微调对正）
  - `insert = 4%`（最轻柔接触下插）
  - `lift = 6%`（稳重抬升脱台）
  - `carry = 12%`（携物收回贴背）
- **`grasp6dof` 点云求解与夹爪策略**：
  - **实心物（`yellow_cube`、`zucchini`）**：下插前保持 **`92 mm` 满张开**最大化容差；动态走廊 Z 窗口（`actual_insertion + 15 mm`，避免高立方体顶面被截断）+ 宽度下限校验；`close_target = width - 24 mm`，智能闭爪收敛（连续 2 帧变化 `<= 0.3 mm` 即停），防空抓门禁 `max(8 mm, close_target + 3 mm)`。
  - **薄壁碗（`bowl`）**：粗观察锁定 `rim_wall` 并向 R1 透传 `force_mode` 与 `ref_xy <= 75 mm` 近邻锁边防跨碗跳边，防空抓门禁 `0.8 mm`。
  - **R1 免复拍条件**：R1 定位相对目标误差 `<= 35 mm` 直接定稿抓取，无需 R2 复拍；若与粗定位偏差超安全门禁（`dXY > 95 mm` 或 `|dZ| > 65 mm`），立即沿 MoveIt 预审安全路径收回贴背并 Fail-Closed 报错。
- **保留的核心安全底线**：
  - 全流程每段轨迹经隔离域 `ROS_DOMAIN_ID=51` MoveIt 28 部件 FCL 碰撞终审；
  - 严格锁定 7 个标定哈希锁文件；携物全过程绝不自动松爪；`Ctrl+C` 或租约中断立即安全停止且绝不自动失能。

---

## 5. 异常处理与日志排查

- **急停**：随时在终端按 `Ctrl+C` 中断（若夹爪仍持物，请先人工托稳再处理，切勿直接运行空载 `recover`）。
- **`park` 提示 `TEACHING_MODE`**：机械臂处于示教模式时会 Fail-Closed 拒动，先退出示教模式并重新使能再试。
- **P1 常驻 MoveIt 清理**：默认跨任务复用 `/tmp/piper_moveit51_shared`（省去约 11–12s 冷启动）；若怀疑规划状态卡死，可在板端以 `PIPER_MOVEIT_PERSIST=0` 触发退出清理，或停止容器残留进程。
- **查看板端详细日志**：终端会打印本次目录 `desktop_run_<时间>`，按需查看末尾日志：
  ```bash
  run_id=替换为终端打印的desktop_run_目录名
  ssh -S none -o BatchMode=yes -o StrictHostKeyChecking=yes -o HostKeyAlias=192.168.123.18 lzq@192.168.123.117 "cd /home/lzq/Project/piper_l_releases/20261117_01/repo/manipulation/piper_l/output/$run_id && ls -1 && tail -40 *_run_*.log"
  ```

---

## 6. 一键回滚板端代码（如需恢复到 2026-11-25 历史版本）

板端 2026-11-25 原始备份保存在 `/home/lzq/Project/piper_l_releases/20261117_01/sdk_fast_simplify_20261125/backup`（如需回滚请注意核对当前工作区一致性）：

```bash
ssh -S none -o BatchMode=yes -o StrictHostKeyChecking=yes -o HostKeyAlias=192.168.123.18 lzq@192.168.123.117 'cp -av /home/lzq/Project/piper_l_releases/20261117_01/sdk_fast_simplify_20261125/backup/* /home/lzq/Project/piper_l_releases/20261117_01/repo/manipulation/piper_l/'
```

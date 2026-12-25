# Go2 / PiPER-L 现场操作手册

版本：2026-12-15　适用平台：Go2 EDU + PiPER-L + 双 RealSense D435i　操作端：Linux 开发机
视觉引擎：统一单模型 `go2_real_unified_yolo11m_seg.pt` + 板端 `127.0.0.1:18870` TensorRT FP16 服务

## 1. 进入项目目录

配网、换路由器及无线故障恢复见[无线配置与恢复手册](GO2_WIRELESS_CONFIGURATION_CN.md)。

```bash
cd /home/liuzeqi/EAI/main/Go2_Codebase/manipulation/piper_l
```

## 2. 开机准备

### 2.1 设备准备

1. **车载供电按“预合空开 + 随狗冷启动”顺序上电**（2026-12-09 隔离测试验证）：先在 Go2 整机断电状态下确认 XT30U、PiPER-L 电源、USB-CAN、双相机及无线网卡全部插紧，机械臂处于安全停放姿态；**预先合上施耐德直流空开（ON）**，再开启 Go2 整机电源冷启动（避免 Go2 开机后热合闸引发瞬态冲击）；Go2 保持卧倒静止。关机或插拔电源接头前，先关闭 Go2 再拉断空开（OFF）。
2. 确认CAN、双相机及无线网卡连接完成。
3. 夹爪空载，作业范围及线缆路径清空。
4. 开发机连接实验 Wi-Fi。Go2 板端开机后由 `go2-wireless.target` 自动启动无线。无线故障时按[配置手册](GO2_WIRELESS_CONFIGURATION_CN.md)接入有线管理。

### 2.2 无线准备

```bash
ip -brief -4 address show wlp4s0
bash run_go2_host_prepare.sh --transport wireless
```

第一行应显示开发机 `192.168.123.111/24`。准备脚本等候板端 `.117` 上线约 3 分钟并校验 SSH 主机密钥，然后进行校时、无线服务核对和 CAN 接口准备。主机密钥或账户校验出错时，脚本立即报告错误。

| 密码提示 | 输入账户 |
| --- | --- |
| `[sudo] password for lzq:` | 板端 `lzq` |
| `[sudo] liuzeqi 的密码：` | 开发机 `liuzeqi` |

正常结果为 `HOST_PREPARED`、无线地址为 `.117`、CAN 为 `UP` 且比特率为 `1000000`。下一步按 2.3 节启动采集，再按第 3 节检查状态。

本步骤完成时钟校准、已有无线服务和CAN接口准备。再次执行前，先按第6节停止当前项目。

### 2.3 启动相机与监视

```bash
bash run_go2.sh start --transport wireless
```

正常结果：终端显示Go2状态新鲜、相机与监视地址。本步骤仅启动采集和监视。

| 页面 | 本机地址 |
| --- | --- |
| 腕相机 | <http://127.0.0.1:18866> |
| 任务与深度监视 | <http://127.0.0.1:18868> |

## 3. 运行前检查

### 3.1 项目状态

```bash
bash run_go2.sh status --transport wireless
```

完整报告：

```bash
bash run_go2.sh status --transport wireless --json
```

核对项目：板端可达、两端网络配置一致、PiPER文件及依赖检查通过、相机页面持续更新、CAN反馈正常。

### 3.2 Go2状态与雷达诊断

```bash
bash run_go2.sh diagnose --transport wireless --seconds 10
```

| 字段 | 含义 |
| --- | --- |
| `sport.count` | 收到的Go2状态数量 |
| `sport.fresh` | 当前Go2状态是否新鲜 |
| `sport.mode` | Go2模式；当前抓取配置使用`7`（卧倒） |
| `sport.error_code` | Go2错误码；正常为`0` |
| `cloud.count` | 收到的雷达点云数量 |
| `cloud.max_gap_s` | 已接收点云之间的最大间隔 |
| `cloud.age_s` | 最后一帧点云的当前帧龄 |
| `passed` | 本次完整传感诊断结果 |

抓取启动前检查 Go2 状态新鲜度、静止状态和错误码。任务期间由操作员保持 Go2 卧倒静止，并保持启动终端与板端连接。雷达诊断单独记录，导航沿用原断流停车处理。

## 4. 机械臂使能与正向回零

本步骤适用于夹爪确认空载时的上电初始化或回零。若机械臂处于关机收纳低位（`[0.0°, 1.0°, -1.0°, 0.0°, 27.0°, 0.0°]`），或触发了重力微垂/急停后需回到贴背低惯量平衡折叠位（`[0.0°, 61.0°, -6.0°, 0.0°, -50.0°, 0.0°]`，与板端 RL `deploy.yaml` 一致），请先确认**已退出示教模式**，再执行本命令（若底盘处于 `go2_rl_ctrl` RL 模式，命令前须加 `GO2_MOTION_BACKEND=rl`）。第2.3节的 `start` 只启动采集和监视。**夹爪可能仍携物时，请先单手在下方托稳物体再执行，勿在未看护时松爪或启动新任务。**

```bash
bash run_go2.sh recover --transport wireless --execute --confirm ATTENDED_GO2_PIPER
```

启动前核对机械臂静止、无驱动故障、夹爪空载且处于已验证的收拢恢复范围。程序按实际夹爪开度检查六轴回零路径。六轴到位并确认静止后，检查夹爪张开路径，再张开到 95.5 mm 准备开度。需复位时保持现场看护，复位可能撤去保持力。

看到 `六轴已回正向零位；空载夹爪已张开到准备开度，保持使能。` 后进入第 5 节。若六轴到位而张爪阶段失败，按第 6.2 节核对现场并保留 `recovery_jaw.jsonl`。恢复起姿、同步流程和报错阶段见[恢复命令执行逻辑](RECOVERY_FLOW_CN.md)。

## 5. 执行抓取并携物收回

操作前确认 Go2 卧倒静止、机械臂已使能且在正向准备位、夹爪空载、作业范围清空。方位以机械臂正向零位为准。

### 5.1 卧倒正前方三类物体抓取（默认推荐 `grasp6dof` 40 秒柔速版）

```bash
# 黄色方块（正前方，全幅 960）
bash run_go2.sh start --transport wireless --fast-prepare --grasp-backend grasp6dof \
  --object yellow_cube --side front --sdk-checked-waypoints --execute --confirm ATTENDED_GO2_PIPER

# 碗（正前方，全幅 640）
bash run_go2.sh start --transport wireless --fast-prepare --grasp-backend grasp6dof \
  --object bowl --side front --sdk-checked-waypoints --execute --confirm ATTENDED_GO2_PIPER

# 西葫芦（正前方，全幅 960）
bash run_go2.sh start --transport wireless --fast-prepare --grasp-backend grasp6dof \
  --object zucchini --side front --sdk-checked-waypoints --execute --confirm ATTENDED_GO2_PIPER

# 可选：开放词汇目标抓取（复用开发机 18875 YOLOE 服务 + auto_geometry 自动几何路由）
bash run_go2.sh start --transport wireless --fast-prepare --grasp-backend grasp6dof \
  --grasp-mode auto_geometry --vision-backend dev_yoloe \
  --vision-url http://192.168.123.111:18875/infer_wrist \
  --target-prompt "crumpled paper ball" --object crumpled_paper_ball \
  --side front --sdk-checked-waypoints --execute --confirm ATTENDED_GO2_PIPER

# 可选：仅无接触悬停核验（不接触、不闭爪，验证落点用）
bash run_go2.sh start --transport wireless --fast-prepare --grasp-backend grasp6dof --hover-only \
  --object yellow_cube --side front --sdk-checked-waypoints --execute --confirm ATTENDED_GO2_PIPER
```

物体摆放在左侧或右侧时，将 `--side front` 改为 `--side left` 或 `--side right`（底盘处于 `go2_rl_ctrl` RL 模式下运行时，在 `bash run_go2.sh` 前加 `GO2_MOTION_BACKEND=rl`）。如需回退旧版 17 步对照模式（约 3 分钟，仅限三类闭集），删掉 `--grasp-backend grasp6dof` 参数即可。

| 参数 | 用途 |
| --- | --- |
| `--object` | 闭集 `yellow_cube`、`zucchini`、`bowl`，或 `grasp6dof` 开放词汇标签名（如 `crumpled_paper_ball`） |
| `--side` | `front` 正前方（当前默认常用）、`left` 左侧、`right` 右侧 |
| `--transport` | `wireless` 无线，`wired` 有线 |
| `--fast-prepare` | P2 缓存模式：隧道健康、本地 7 哈希锁未变且 30 分钟内已过完整核验时，跳过重复 SSH 探针加速启动（异常自动回退） |
| `--grasp-backend` | `grasp6dof` 启用纯板端单帧 6-DoF 抓取快车道（推荐，保持 `steady` 轻柔稳重动作）；省略则为默认 `legacy` 17 步 |
| `--grasp-mode` | `legacy_class`（默认三类闭集）或 `auto_geometry`（开放词汇自动按尺寸/曲率路由 `solid_antipodal` / `rim_wall`） |
| `--vision-backend` | `local_trt`（默认板端 `18870` TRT）或 `dev_yoloe`（调用开发机 `18875` `open_vocab_yoloe_server`） |
| `--vision-url` / `--target-prompt` | `dev_yoloe` 后端专用：开发机 `/infer_wrist` 地址与自然语言目标提示词 |
| `--hover-only` | 仅 `grasp6dof` 有效：下降至正上方近距安全悬停后直接收回，不触碰物体、不闭爪 |
| `--sdk-checked-waypoints` | 选用通过路径检查的 SDK 轨迹点执行分支 |
| `--execute --confirm ATTENDED_GO2_PIPER` | 显式启动现场看护下的机械臂任务。省略时，`start` 仅准备采集和监视 |

### 5.2 任务流程与完成判定

- **`grasp6dof` 快车道流程**：贴背快检 + MoveIt 签名缓存起手轨直达粗观察 → 同进程采帧与 `18870` TRT 掩膜解算 → 28 部件热 MoveIt（P1 共享 `/tmp/piper_moveit51_shared`）终审 → 粗直达 `+12.5 cm` 近距黄金区 → 近距静拍 1 帧精校准（偏差 `<= 35 mm` 免二次复拍；实心物 `92 mm` 满张开下插，碗锁定 `rim_wall` 防跳边）→ 智能闭爪收敛与防空抓双校验 → 稳重收回贴背位并保持夹持使能。
- **`legacy` 17 步经典流程**：目标侧俯视观察 → RGB-D 粗定位 → 动态细观察与视觉微调 → 抓取规划及碰撞检查 → 下降夹取 → 采集夹持参考并检查携物路径 → 抬升前加载随动模型 → 抬升并验证随动 → 携物收回到固定正向姿态。

**任务结束时机械臂保持使能，夹爪保持夹持。当前 Go2 入口使用携物保持模式，不自动放回或松爪。** 每次任务重新识别目标位置，在闭爪前保持物体位置不变。

| 关键日志 | 判定 |
| --- | --- |
| `PAYLOAD_VISION_MODEL_READY_BEFORE_LIFT` | 抬升前随动模型已加载 |
| `CARRY_RETURN_LIFT_HELD` | 抬升到位并保持 |
| `AUTOMATIC_OBJECT_FOLLOW_VERIFIED_BEFORE_CARRY` | 抬升后新帧确认物体随动，允许携物收回 |
| `PICK_LIFT_CARRY_HELD` | 携物收回到位，继续使能和夹持。现场核对方块仍在夹爪中 |

模型加载和抬升后随动核验分开计时。抬升后核验窗口为 20 秒，黄色方块仍须通过三帧证据检查。核验失败或超时会停止后续收回，按第6节处理。

### 5.3 收回尾段复测

先按第 6.2 节核对上一轮夹持状态。重新测试时使用第 5.1 节命令。检查本轮 `finetune/finetune_policy_effective.json` 的 `strategy` 为 `direct_pregrasp`，以及末段日志依次出现 `CARRY_RETURN_LIFT_HELD`、`AUTOMATIC_OBJECT_FOLLOW_VERIFIED_BEFORE_CARRY` 和 `PICK_LIFT_CARRY_HELD`。出现跟踪异常时保留 `carry_execute.jsonl`，其中的 `SDK_WAYPOINT_NO_PROGRESS_DETAIL` 记录目标和反馈。

### 5.4 Go2 流程的静止抓取交接

完成第 5.3 节复测后，再测试现有捡垃圾网关向 PiPER-L 传递物体类别和左右侧。此项仅验收卧倒后的抓取交接。先结束旧网关实例，确认 Go2 已卧倒静止并完成第 2、3 节检查。在原 Go2 网关的 ROS 运行环境中，从仓库根目录开启第一个终端：

```bash
cd /home/liuzeqi/EAI/main/Go2_Codebase
bash integration/run_go2_task_gateway.sh --execute \
  --piper-pick-handoff-file /tmp/go2-piper-pick-checkpoint.json \
  --resume-stationary-piper-pick yellow_cube right
```

在第二个终端从同一仓库目录查看生成的抓取命令：

```bash
python3 integration/piper_pick_handoff.py /tmp/go2-piper-pick-checkpoint.json
```

核对物体、方向和现场状态后，执行同一命令并加上 `--execute --confirm ATTENDED_GO2_PIPER`。PiPER-L 启动时重新核验 Go2 静止状态。网关在此模式下保持底盘停止，抓取完成后仍保持卧倒。携物起身、行走和投放分别验收后再接入整轮自动任务。

## 6. 关机靠稳收纳（`park`）、停止与重新运行

### 6.0 关机前一键防掉落靠稳收纳（推荐每次断电前使用）

确认夹爪空载且机械臂处于使能态（非示教模式）：

```bash
bash run_go2.sh park --transport wireless --execute --confirm ATTENDED_GO2_PIPER
```

系统将先回正 `J1/J4/J6 → 0°` 并抬腕 `J5 → +27.0°` 避开扩展坞与线束，再以 `8%` 柔速将臂放到限位内侧靠实位 `[0.0°, 1.0°, -1.0°, 0.0°, 27.0°, 0.0°]` 并**保持使能**，避免直接从贴背高位断电猛砸机身。关电源后下次开机，按第 4 节执行 `recover` 即可抬回贴背准备位。

### 6.1 停止项目

```bash
bash run_go2.sh stop --transport wireless
```

停止本项目任务、相机、监视和页面隧道，保留无线通信服务。任务中断采用原PiPER执行器处理；停止后核对现场机械臂状态。

### 6.2 重新运行

1. 查看本次停止原因及日志，现场确认机械臂姿态、使能和夹持状态。
2. 若夹爪仍持物或状态不明，保留现场并先处理夹持状态。避免直接执行空载回零、松爪或重复抓取。
3. 确认夹爪空载并排除故障后，执行第3节检查，按需执行第4节恢复。
4. 重新摆放物体，执行第5节命令。

## 7. 日志与故障处理

开发机日志：`output/go2_runtime/<运行时间>/`。每次命令启动时打印实际目录。

| 文件 | 内容 |
| --- | --- |
| `readiness.json` | 环境、设备及配置核对 |
| `base_status.json` / `live_base.json` | Go2状态与静止判定 |
| `board_task.log` | 板端机械臂任务输出 |
| `blocked.json` | 本次阻断原因 |
| `sensor_diagnostic.json` | Go2状态及雷达诊断 |

板端采集与进程日志：容器内`/tmp/piper_l_go2_runtime/`。机械臂分阶段日志位于板端发布目录的 `manipulation/piper_l/output/desktop_run_<运行时间>/`，实际目录由终端打印。

| 板端任务文件 | 内容 |
| --- | --- |
| `grasp6dof/grasp6dof_plan.json` | `grasp6dof` 终版抓取解算位姿、目标模式与阶段耗时明细（`timing_ms`） |
| `grasp6dof/grasp6dof_moveit_audit.json` | `grasp6dof` 28 部件 MoveIt FCL 全路径终审证据 |
| `grasp6dof/grasp6dof_execute.jsonl` | `grasp6dof` 执行日志、智能闭爪开度变化与 `PICK_LIFT_CARRY_HELD` 事件 |
| `contact_proposal.json` | （`legacy` 模式）抓取计划，黄色方块下探量查看 `insertion_m` |
| `carry_return.collision.json` | （`legacy` 模式）抬升及携物路径碰撞检查 |
| `carry_execute.jsonl` | （`legacy` 模式）抬升、随动验证及携物保持事件 |
| `carry_execute.payload_follow.log` | （`legacy` 模式）模型加载、取帧、推理及三帧核验耗时与错误 |
| `carry_execute.payload_follow.json` | （`legacy` 模式）视觉子进程写入的随动判定结果 |

| 现象 | 处理 |
| --- | --- |
| 无线 SSH 不可达或开发机地址不符 | 查看[无线故障排查与有线恢复](GO2_WIRELESS_CONFIGURATION_CN.md#4-无线故障排查与有线恢复) |
| 未收到新鲜 Go2 状态 | 执行第 3.2 节，仍有异常时按配置手册检查无线转发 |
| 相机页面无画面 | 核对USB连接，停止项目后重新执行第2.3节 |
| CAN为DOWN或反馈过期 | 停止项目，执行第2.2节，再检查状态 |
| 时钟检查失败 | 停止项目，执行第2.2节校时及CAN准备 |
| `park` 报处于示教模式 (`TEACHING_MODE`) | 双击腕部示教按键退出示教并重新使能后再执行 `park` 或 `recover` |
| `grasp6dof` 近距偏移超门禁或闭爪异常 | 检查目标是否反光/半遮挡/超正前方扇区；可加 `--hover-only` 试探落点后再正式抓 |
| 目标未识别或深度无效 | 查看本次检测图及报告，检查目标入镜、遮挡和深度图 |
| 随动模型加载超时 | 查看 `carry_execute.payload_follow.log` 的模型阶段。本次停止在抬升前 |
| 抬升后随动核验失败或超时 | 查看同一视觉日志最后阶段及随动结果文件。现场核对夹持状态，按第6.2节处理 |
| 轨迹、碰撞或执行监控报错 | 保留本次日志，依据具体阶段和反馈处理后重新运行 |

## 8. 当前运行与验收状态

| 项目 | 状态 |
| --- | --- |
| 桌面PiPER算法、模型、标定、夹爪及SDK执行配置 | 保留并部署（7 哈希锁 SHA256 一致） |
| 统一三类视觉模型 + 板端 `18870` TensorRT FP16 引擎 | 已部署并实机验证（`yellow_cube`/`zucchini` 960，`bowl` 640） |
| `grasp6dof` 6-DoF 快抓 + `steady` 柔速 + P1 常驻 MoveIt + P2 缓存 | 已双端部署并实机验收 `yellow_cube`（`40.2s` / 抓物本体 `33.5s`）；`bowl` / `zucchini` 早期均已实机抓通，P1+P2 上线后待顺手复测确认 |
| `park` 一键关机防砸靠稳收纳（`[0°, 1°, -1°, 0°, 27°, 0°]`） | 已完成双端代码部署与 `py_compile`/单测，待首次真机跑通确认 |
| 完整三物自主巡检（`waypoint` + `grasp6dof`） | 底盘运控新方案正在独立迭代联调；抓取接口保持向后兼容（`PICK_LIFT_CARRY_HELD`） |
| 雷达间歇断流 | 已记录，有线与无线分别对照 |

容器开机仅运行等待进程。机械臂任务通过第4、5节命令启动。

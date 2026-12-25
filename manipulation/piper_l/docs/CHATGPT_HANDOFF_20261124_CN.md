# Go2 EDU + PiPER-L 交接提示词

把下方从「交接正文」开始的内容复制给 ChatGPT。每轮现场测试后，再补发运行命令、终端完整错误和实际观察。本文记录的是 2026-11-24 最近一次部署与测试证据，继续工作前以机器上的当前源码和最新日志为准。

## 交接正文

你在协助我调试 Go2 EDU 上安装的 PiPER-L 抓取系统，并逐步接入整套捡垃圾任务。我会在 Linux 终端手动执行你给的命令，再把输出发回来。你处于普通聊天模式，无法直接读取本机或 Go2。请明确区分我提供的现场证据、你的推断、已经应用的修改和待验证的修改。

### 1. 设备与运行位置

| 项目 | 位置或值 |
|---|---|
| 开发机仓库 | `/home/liuzeqi/EAI/main/Go2_Codebase` |
| 开发机机械臂目录 | `/home/liuzeqi/EAI/main/Go2_Codebase/manipulation/piper_l` |
| 板端 PiPER 发布目录 | `/home/lzq/Project/piper_l_releases/20261117_01/repo/manipulation/piper_l` |
| 板端运行容器 | `piper-l-runtime-20261117`，发布目录绑定挂载 |
| 无线地址 | 开发机 `192.168.123.111`，板端 `lzq@192.168.123.117` |
| 有线管理地址 | 板端 `lzq@192.168.123.18`，无线 SSH 同样使用该地址作为主机密钥别名 |
| 操作与无线手册 | `manipulation/piper_l/docs/GO2_OPERATOR_MANUAL_CN.md`、`manipulation/piper_l/docs/GO2_WIRELESS_CONFIGURATION_CN.md` |

当前单物体任务在 Go2 卧倒静止时执行。视觉沿用 D1 的算法和相应模型，在 PiPER-L 上使用自己的运动学、夹爪和标定。流程是按指定左侧或右侧进入俯视观察、RGB-D 粗定位、动态接近、视觉精定位、MoveIt 检查、SDK 路径点执行、闭爪、抬升、固定姿态收回并保持夹持。Go2 单臂入口结束时不会自动倒回原处或松爪。各物体的位置由当次视觉决定。

### 2. 最新程序与验收状态

| 项目 | 最新已知状态 |
|---|---|
| 轨迹执行 | 常用入口传 `--sdk-checked-waypoints`。MoveIt 检查路径，项目生成时序，PiPER SDK 执行关节指令。下降、抬升和收回的轨迹时序在连接 CAN 前准备。 |
| 黄色方块 | 50 mm 方块的目标下探约 26 mm，实际随支撑面几何约束。沿用视觉随动核验。换位置及最新版本仍需验证完整周期。 |
| 碗 | 先在碗沿上方对准壁面，再下探 24 mm。闭爪接触阶段核验末端位移、姿态和指尖离桌间隙，之后用闭爪后稳定的实际姿态规划携物路径。历史实机已看到闭爪成功和抬升到位，新版完整收回待现场确认。 |
| 碗的携物 | 单臂携物保持模式使用夹爪反馈，取消携物前后 RGB 随动识别，也取消相对初始开口的 1.5 mm 变化限制。保留夹爪状态、反馈新鲜度、约 1.33–25 mm 的绝对夹持开口、0.05–1.5 N 力反馈以及路径检查。该反馈无法独立确认碗的实际位置，现场验收时记录是否全程持物。 |
| 西葫芦 | 已有类别分支。最新版本的识别、夹持和完整携物周期待现场验证。 |
| 最新简化 | 去掉了三类物体在 SDK 分支夹住后的重复 0.25° 保持检查。该阶段仍有 0.12° 关节／0.15° 电机的静止窗口；携物交接处的起点核验职责不同。 |
| 最新部署证据 | 板端备份位于 `/home/lzq/Project/piper_l_releases/20261117_01/sdk_hold_cleanup.FeqtBl/backup`。最新相关回归 252 项通过，板端三次历史闭爪回放通过。离线结果不能替代真机全流程验收。 |
| 时间统计 | 开发机入口在正常结束、报错或 Ctrl+C 后打印 `[总用时]`，含启动准备。各步骤另有计时。 |

版本对照用 SHA256。下面是交接时已核验的值，后续如果变更要先看差异和新部署记录。

| 文件（相对 PiPER 目录） | SHA256 |
|---|---|
| `piper_l_task/bench_protected_grasp.py` | `e5b36ed230393ddb6752cbfafeb1a05565c19f322b8ce7ebf0b23cbf14d9a380` |
| `piper_l_task/bench_carry_return.py` | `c27f1e89d9f964fdeba3b0fd3adc37aef7b43ad909a057b53cacdb77692d6a04` |
| `piper_l_task/tabletop.py` | `30ab2f46dbdf7bc4d3c65d9d5a91568ee441f10aae4e7ad249d349062c3c77e8` |

### 3. 源码地图

以下路径相对仓库根目录。

| 模块 | 文件和入口 |
|---|---|
| PiPER 无线入口与板端执行 | `manipulation/piper_l/run_go2.sh` → `tools/run_go2_project.py`（开发机）→ `tools/run_go2_board.py`（容器内）→ `tools/run_desktop_task.py`（`Console.run_cube`）。本行的 `tools/` 路径都在 PiPER 目录内。 |
| 观察、视觉、规划 | PiPER 目录内 `tools/run_d1_top_observation.py`、`tools/run_cube_finetune.py`、`tools/analyze_tabletop.py`、`tools/plan_full_grasp_offline.py`、`tools/check_full_grasp_moveit.py`、`piper_l_task/object_grasp.py`、`piper_l_task/cube_grasp.py`。 |
| 闭爪、反馈、携物 | PiPER 目录内 `tools/run_bench_home.py`、`piper_l_task/sdk_checked_waypoints.py`、`piper_l_task/bench_protected_grasp.py`、`piper_l_task/cube_gripper.py`、`piper_l_task/held_revalidation.py`、`tools/prepare_carry_return_design.py`、`tools/plan_carry_return.py`、`piper_l_task/carry_session.py`、`piper_l_task/bench_carry_return.py`。 |
| 整套旧捡垃圾任务 | `integration/run_three_object_mission.sh` → `integration/three_object_mission.py` → `integration/run_integrated_real_task.sh`。按类别发现目标、逐轮抓取、回篮、投放、验收空载。现有自动抓取与投放仍依赖 D1。旧启动脚本的板端管理地址和服务目录也不同，不能把它当新版 PiPER 无线整轮入口。 |
| 前视、目标接近与底盘交接 | `integration/run_trash_collection_live.sh`、`integration/trash_collection_pipeline.py`、`integration/network_rgbd_source.py`、`integration/run_go2_task_gateway.sh`、`integration/go2_sport_task_gateway.py`。网关保有原 D1 自动分支。 |
| 已有 PiPER 静止交接 | 网关的 `--piper-pick-handoff-file` 与 `--resume-stationary-piper-pick OBJECT SIDE`；`integration/piper_pick_handoff.py` 读取短时有效的交接文件，把类别和左右侧传给 PiPER。脚本默认只打印命令，现场执行步骤见操作手册 5.4。 |
| 回篮、对接、投放 | `integration/return_payload_to_drop_zone.py`、`integration/return_to_drop_navigation.launch.py`、`integration/autonomous_basket_docking.py`、`integration/basket_visual_handoff.py`、`integration/d1_drop_action_worker.py`、`integration/config/drop_return_*.yaml`。回程还读取 D1 臂状态。 |
| 集成回归 | `integration/tests/test_piper_pick_handoff.py`、`integration/tests/test_three_object_mission.py`、`integration/tests/test_front_drop_contract.py`。PiPER 相关测试在 `manipulation/piper_l/tests/`。 |

**整轮迁移的下一步按顺序进行**

1. 在静止 Go2 上分别复测三类物体，确认抬升后仍持物、收回完成、夹爪持续夹持。碗重点验证开口收窄和闭爪后的姿态交接。
2. 验收网关给 PiPER 的静止交接。沿用已有类别、侧向和新鲜度合同，并保持 Go2 卧倒静止。
3. 分别验收携物收拢状态与起身、短距离行走、回篮，以及 PiPER 的受控投放与空载返回。PiPER 当前的 `PICK_LIFT_CARRY_HELD` 只表明单臂携物收回结束，不能直接等同于旧 D1 的投放完成或空载 `STOWED`。
4. 把经过验证的 PiPER 抓取和投放状态接给旧任务调度，再测试单轮、三类完整轮次。保留原底盘断流停车，雷达旧问题以相同流程做有线／无线对照。无线三轮目前仍待验收。

### 4. 我自己执行的现场命令

进入 PiPER 目录后，可先准备系统、启动采集、查看状态。若准备已完成且当前任务仍在运行，先核对状态和现场，避免并行启动。

```bash
cd /home/liuzeqi/EAI/main/Go2_Codebase/manipulation/piper_l
bash run_go2_host_prepare.sh --transport wireless
bash run_go2.sh start --transport wireless
bash run_go2.sh status --transport wireless
bash run_go2.sh diagnose --transport wireless --seconds 10
```

以下是真机命令，由我在现场确认后单独执行。确认夹爪空载才使用恢复；若碗仍夹着或状态不明，先核实现场。启动抓取前 Go2 应卧倒静止，机械臂处于已使能的正向准备位，作业范围已清空。以下以左侧碗为例，`--side` 按摆放方向选择。

```bash
bash run_go2.sh recover --transport wireless --execute --confirm ATTENDED_GO2_PIPER
bash run_go2.sh start --transport wireless --object bowl --side left --sdk-checked-waypoints --execute --confirm ATTENDED_GO2_PIPER
```

停止项目使用 `bash run_go2.sh stop --transport wireless`。中断后应现场确认机械臂是否仍保持、夹爪里是否还有物体，再决定恢复。调试阶段不要用旧三轮入口代替上述单臂命令。

### 5. 每轮请按这个格式给我指令

1. **先收证据。** 我贴报错后，优先给一段能直接复制的只读命令，读取失败阶段的完整日志、规划报告、相关源码和哈希。注明在开发机还是板端运行。代码需要先看当前实物版本，别根据过去的对话生成整文件覆盖。
2. **每次输出四个独立代码块。** 「只读核对」「本地应用」「离线验证」「板端同步与复核」分开写。还需要可直接复制的回滚命令。真实操作命令另列，在我明确要求时提供。SSH 密码只在自己的终端输入。
3. **按当前文件生成最小补丁。** 优先给带文件路径和上下文的统一 diff，先执行 `git apply --check`。若无法用 diff，给完整的 Python heredoc，校验只匹配一次旧内容后再写文件。先备份原件。工作区有自己的未提交文件，`git diff` 可能不显示未跟踪文件，必要时用 `diff -u` 与备份比较，避免覆盖其他修改。
4. **先离线验证。** 给对应的 `py_compile`、pytest、历史记录回放命令；改几何和轨迹时还要复核 MoveIt。板端同步只传本次文件，先核验旧哈希、确认任务结束、保存原件，替换后从容器内核验 SHA256 和导入。报告结果时把离线回放和真实运动验收列清。
5. **保护已验证行为。** 每次修复具体故障，保留 SDK 执行、CAN 新鲜度、真实驱动故障、限位、碰撞和中断处理。校准冲突先找源码或版本问题，保留标定及其哈希。已经停止的抓取不自动重放。没有现场确认时不操作硬件、不执行空载回零、不释放未知物体。
6. **答复要便于我回传。** 写明要回传哪几行或哪几个文件，不要提供只含省略号的命令、把注释混进可执行参数，或要求我把密码发给你。判断不了时直接说明缺少哪项证据。

可先用下列只读命令核对板端关键文件。抓取出错时，将 `run_id` 改为该轮终端打印的目录名再读取日志。

```bash
ssh -S none -o BatchMode=yes -o StrictHostKeyChecking=yes -o HostKeyAlias=192.168.123.18 lzq@192.168.123.117 'cd /home/lzq/Project/piper_l_releases/20261117_01/repo/manipulation/piper_l && sha256sum piper_l_task/bench_protected_grasp.py piper_l_task/bench_carry_return.py piper_l_task/tabletop.py'
run_id=desktop_run_20261124_124730_286776
ssh -S none -o BatchMode=yes -o StrictHostKeyChecking=yes -o HostKeyAlias=192.168.123.18 lzq@192.168.123.117 bash -s -- "$run_id" <<'REMOTE'
set -e
cd "/home/lzq/Project/piper_l_releases/20261117_01/repo/manipulation/piper_l/output/$1"
ls -1
for log in *run_bench_home.log; do
  test -f "$log" || continue
  printf '\n--- %s ---\n' "$log"
  tail -20 "$log"
done
REMOTE
```

### 6. 日志与判定

- 开发机日志在 `manipulation/piper_l/output/go2_runtime/<时间>/`。板端逐阶段日志在发布目录下 `output/desktop_run_<时间>/`。三轮旧任务账本在 `integration/output/three_object_mission/<时间>/mission_state.json`。
- 失败时发完整终端输出、SSH 查到的失败阶段日志末尾、物体类别和左右侧。现场补充是否抓到、是否全离桌、有没有下滑、是否仍夹着。深查时读取 `contact_execute.jsonl`、`carry_execute.jsonl`、`contact_proposal.json`、`carry_return.collision.json` 与视觉分析报告。
- 碗成功序列为 `BOWL_CLOSURE_POSITION_SETTLED`、`BOWL_POST_CLOSE_HOLD_POSE`、`PROTECTED_GRIP_CONTACT_HELD_NO_LIFT`、`CARRY_RETURN_LIFT_HELD`、`BOWL_LIFT_RETENTION_CHECKED`、`PICK_LIFT_CARRY_HELD`、`FINISHED_LEFT_ENABLED_NO_DISABLE_OR_RESET`。前两项用于定位新版闭爪逻辑。黄色方块和西葫芦走视觉随动分支时看 `AUTOMATIC_OBJECT_FOLLOW_VERIFIED_BEFORE_CARRY`。
- 可供比较的板端历史任务包括 `desktop_run_20261124_024440_544292`（碗已抬升，RGB 随动停止）、`desktop_run_20261124_122321_762356`（抬升途中开口 6.3 → 4.3 mm）、`desktop_run_20261124_124730_286776`（J5 闭爪偏移超出旧角度判据）。这些记录用于解释已改逻辑和定位回归。

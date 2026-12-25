# Go2 + D1 真机快速操作页

> 2026-10-08：三类各一次使用 [当前三类操作手册](../integration/docs/THREE_OBJECT_OPERATOR_GUIDE_CN.md)。类别接口已部署；最新通信补丁待部署和静止验证，三轮真机仍未通过。下文为历史单类入口，不要混用。

适用目录：`/home/liuzeqi/EAI/main/Go2_Codebase`。本页用于日常操作；部署、原理和故障解释见[详细手册](INTEGRATED_REAL_ROBOT_OPERATOR_GUIDE_CN.md)，返航本次修改见[返航修复记录](../integration/docs/return_navigation_fix_20260920.md)。

> 当前“从找垃圾到投放后继续巡检”的统一入口与最新门槛，以[完整流程操作手册](../integration/docs/MVP_REPEAT_CYCLE_CN.md)为准。下文 A/B/C/D 是早期分段调试模式，其中的“暂停使用/尚未验收”标记不代表统一入口的当前代码状态；也不要把早期分段命令与统一入口同时运行。

2026-10-08 定位更新：从记录的篮旁固定起点开机，定位会自动给出初始位姿并等待实际激光匹配，不再每次手点 RViz；从其他位置开机仍需手动定位。具体启动和重新标定步骤见完整流程手册的“开机定位”部分。

## 0. 先看这一条

真机无人监管时，不运行本页任何带运动含义的命令。`--execute*`、`--commissioning*`、`--recover-stowed` 都会让真机运动。当前只允许读取状态、查看日志或编辑代码。

## 1. 日常只使用开发机的一个终端

提示符应为 `liuzeqi@liuzeqi-ROG...$`，不是 Go2 的 `lzq@ubuntu`，也不是 Docker 的 `root@ubuntu`：

```bash
cd /home/liuzeqi/EAI/main/Go2_Codebase/integration
```

只读检查，不会运动：

```bash
./run_integrated_real_task.sh --status
./run_integrated_real_task.sh --arm-status
```

空夹爪可启动任务的机械臂状态必须为：

```text
state: 1
payload_state: 0
canonical_pose: 0
```

## 2. 运行前现场检查

操作员必须在真机旁，并逐项确认：

1. 遥控器和急停可立即使用；
2. Go2 站稳，前进、转身、横移和返航区域内无人、无电缆和障碍；
3. D1 接近 STOWED，夹爪为空，机械臂扫掠区清空；
4. 没有另一套 Nav2、建图、探索、视觉跟随或 Sport 网关；
5. 开发机能访问板端：`ping -c 2 192.168.123.18`。

若遥控器在旧导航任务后响应变慢或走路手感变化，先在操作员看护下执行：

```bash
./run_integrated_real_task.sh --restore-manual-control --confirm GO2_ATTENDED
```

该命令只发送 `FreeAvoid=OFF`，不发送速度、STOPMOVE、站立或趴下命令。执行后用遥控器小幅验证；无人监管时禁止执行。

## 3. 选择一种模式

**当前返篮相关模式（A/C/D）均暂停真机执行。**新正面预停靠点尚未验收，配置会阻止这些模式进入返篮导航；B 只运行抓取、不返篮。以下保留命令供完成验收后使用。

2026-09-27 更新：黄色篮子前的站姿空载演示已由操作员确认，固定目标为
`base_link (0.70, 0.01, -0.225) m`。**这不等于载物投放或从巡检区自动返篮已验收**；
新的整合入口仍由配置门禁锁住，不能直接运行。Go2 重启后即使原地未动，也必须重新
建立地图定位并确认 RViz 中激光与地图重合。

### A. 先跑通“不抓物”的完整流程

```bash
./run_integrated_real_task.sh --commissioning-return-no-payload
```

它会真实执行 Go2 的找物、靠近、转身、横移、趴下、站起、地图返篮和巡检，但不会向 D1 下发抓取，也不会开夹爪。这个模式只能验证流程，不能作为抓取成功证据。

### B. 真实抓取，抓住后原地保持

```bash
./run_integrated_real_task.sh --execute
```

### C. 真实抓取，抓住后返回黄色篮子

**暂停使用（2026-09-23）：**原右侧返篮点已被正面可见候选点替代；新点的航向存在静止漂移，还没有完成路径规划和有人监管到位验收。当前命令会在发出返篮运动前因验证标记不足而拒绝。不要通过手改标记绕过。

```bash
./run_integrated_real_task.sh --execute-return-to-drop
```

当前真实返篮到位后仍保持夹持，不会自动松爪。站姿投放仍先做 plan-only 验证。

载物返篮、视觉停靠、固定前伸投放已接入受门禁的单轮入口：

```bash
./run_integrated_real_task.sh --execute-pick-to-front-drop \
  --confirm SUPERVISED_FRONT_DROP
```

**目前不要运行**：配置中的预停靠点仍是 `pending_nav_verification`，
`standing_drop.enabled` 仍为 `false`，载物投放尚未真机验收。入口会在抓取前拒绝，
不会为了“跑通流程”伪造载物成功或自动张爪。参见
[固定前伸验收记录](../integration/docs/FIXED_FRONT_DROP_COMMISSIONING_CN.md)。

### D. 只从“已站立”状态验证返篮（不识别、不抓取）

只有 Go2 已站稳、现场有人、确认没有负载、已经运行并人工对齐 `front_basket_localization.launch.py`，且没有其他运动节点时才能运行。当前候选点首次验收还未完成，以下命令仅供该次受监护验收，不能作为日常返篮命令：

```bash
./run_integrated_real_task.sh \
  --commissioning-return-only \
  --confirm GO2_STANDING_NO_PAYLOAD \
  --use-existing-localization
```

这个入口不会让趴下的 Go2 自动站起。当前 Go2 若是趴下状态，不得运行该命令。

## 4. 当前 Go2 动作顺序

```text
前相机找到黄色立方体
-> 居中确认 3 s
-> 前进 0.20 m
-> 视觉 + LiDAR 选择可转方向
-> 转约 97°
-> 向物体侧横移 0.18 m
-> 再前进 0.10 m
-> 趴下
-> D1 自动抓取（联调模式跳过）
-> 成功持物后站起
-> 有边界的 Nav2 返回黄色篮子
```

篮子正面预停靠候选点为地图坐标 `(-1.750, 0.410, -86°)`，**尚非可执行返篮目标**；旧右侧点已弃用。巡检重入点仍是 `(-1.10, 0.10, 10.55°)`。详情见 [正面预停靠点记录](../integration/docs/front_basket_staging_20260923.md)。

返篮起步时额外执行一次自适应安全判断：

```text
前方 >= 0.75 m -> Smac Hybrid 规划可前进/倒车曲率路径
前方被挡、后方 >= 0.90 m -> Nav2 碰撞检查后慢退 0.20 m，再重新规划
前后都不足或 LiDAR 数据不完整 -> 不动并报错
曲率路径越界或代价地图无法规划 -> 不动并报错
```

每次最多短退一次，随后重新规划。普通返篮路径为 Smac Hybrid `REEDS_SHEPP`，最小
转弯半径 `0.45 m`，并使用 `allow_reversing: true`。RPP 原地转向已关闭，所以
只能以最多 `0.08 m/s`、`0.20 rad/s` 沿连续前进/倒车曲率路径改变朝向。路径只规划一次，
通过运输边界检查后锁定交给 `FollowPath`，不会每秒在左右路线之间切换。

2026-09-21 一次运行生成了 31 点锁定路径且控制器报告到达，但现场确认 Go2 没有到达
篮子。原因是任意摆放后没有初始化地图位姿，导航从错误的 `map -> base` 开始。该次
结果不算真机验收；返篮前必须设置 `2D Pose Estimate` 并确认激光与地图墙体重合。

返篮启动会等待最多 8 秒取得一帧新鲜的 360° `/scan`。该订阅使用传感器
Best Effort QoS；量测中的正无穷 `+inf` 表示该方向在雷达量程内没有障碍，会按
`range_max` 处理，而 `NaN` 和负无穷仍按无效数据安全拒绝。

返篮控制器在 15 秒内既没有里程计平移 `0.20 m`、也没有里程计转角 `0.10 rad`，
就会以 `Failed to make progress` 停止。注意踏步打滑可能让 odom 虚报偏航，
`RETURN_DIAG` 只能辅助诊断，现场看到的机身运动优先。该节点只有订阅，没有发布能力。

## 5. 运行期间的控制权

- 主程序运行时，禁止同时用遥控器下发普通行走命令；自动网关会周期性发送 Sport 命令和稳定用 STOPMOVE，两套控制会互相覆盖。
- 遇到危险时使用急停；普通中止按主终端 `Ctrl+C`。
- `Ctrl+C` 后等待出现 `Local motion processes stopped`，再恢复遥控操作。
- 返航结束或中止时，程序会再次请求 `FreeAvoid=OFF`；若提示恢复失败，操作员在场时执行第 2 节的恢复命令。

## 6. 当前关键报错

| 信息 | 含义 | 处理 |
| --- | --- | --- |
| `arm_joint_feedback_unavailable_before_final_forward` | 复用的旧 D1 进程只发布 `/joint_states`，网关没有收到新的 `/d1/joint_states` | 新网关会兼容旧话题，但只接受完整 `Joint0..Joint5`；联调可继续。真实抓取前应安全重启 D1，直到启动日志出现 `D1 JOINT FEEDBACK READY: /d1/joint_states`。 |
| 遥控器久置后响应慢、步态像被限制 | 旧返航导航将 Unitree `FreeAvoid` 留在 ON，或自动任务仍在发布 Sport 命令 | 先 `Ctrl+C` 停止自动任务；操作员在场时运行 `--restore-manual-control --confirm GO2_ATTENDED`。新版返航不再自动打开 FreeAvoid。 |
| `Adaptive start refused...` | 前、侧、后空间不足，或等待 8 秒后仍没有新鲜的四向 `/scan` | 机器人不会运动；人工查看障碍和雷达，不要重复强行启动。正 `inf` 已会按无障碍处理。 |
| `Failed to make progress` | 15 秒内既未平移 `0.20 m`，也未转动 `0.10 rad`，常见于原地踏步、打滑或实障碍 | `Ctrl+C`，查看同次 `navigation.log` 中的 `RETURN_DIAG`；不要把 `allow_reversing` 全局打开。 |
| `Nav2 could not compute a path` | 定位/地图/边界或起终点附近代价过高 | 查看返航日志；当前返篮使用完整 `/map`，运输边界与巡检边界分开。 |

若启动日志出现：

```text
D1 physical joint feedback acquired from legacy topic /joint_states
```

表示安全门已有反馈，但运行的是旧 D1 话题合同。它可用于“不抓物”联调；真实抓取前应重启/更新 D1。不要删除 STOWED 安全检查。

## 7. STOWED 恢复与停止

先确认板端容器是否存在：

```bash
./run_integrated_real_task.sh --status
```

若显示 `D1 STOPPED`，不能直接执行 `--recover-stowed`，否则会报 `No such container`。在机械臂已托稳、夹爪为空、工作区清空、操作员和急停都在现场时，从开发机先启动板端 D1-only 容器：

```bash
ssh lzq@192.168.123.18 /home/lzq/Project/Go2_Codebase/integration/manage_go2_board_services.sh start --confirm REAL_ROBOT_READY --d1-only
```

D1 启动也可能调整机械臂关节，务必继续扶稳和看护。若提示 D1 Actions 已启动但姿态不是 STOWED，容器会保留运行；不要重复启动，直接执行下面的恢复命令。`--recover-stowed` 只对已运行容器有效：

```bash
./run_integrated_real_task.sh --recover-stowed --confirm STOWED_MOVE
```

成功输出：`STOWED reached and Joint6 is fully open.`

完整的开机—定位—拾取—返篮—投放—巡检顺序见[统一入口操作手册](../integration/docs/MVP_REPEAT_CYCLE_CN.md)。

主任务按 `Ctrl+C` 后，D1 会保留运行以便检查。只有 `--arm-status` 已确认 `1 / 0 / 0` 时才停止板端 D1：

```bash
./run_integrated_real_task.sh --stop-board --confirm SAFE_TO_STOP_D1
```

夹爪持物、FAULTED 或姿态未知时禁止停止 D1。

# Go2 + D1 拾取—返篮—投放—继续巡检：真机操作手册

> 2026-10-08：本页保留旧黄色立方体重复循环说明。三类各一次任务请看 [三类操作手册](THREE_OBJECT_OPERATOR_GUIDE_CN.md)；新接口尚需板端部署，不要混用入口。

适用位置：开发机 `/home/liuzeqi/EAI/main/Go2_Codebase/integration`。本手册的入口是**整个项目流程**，不是单独的篮子停靠程序。当前代码已完成离线检查；整条真机链路还不能宣称验收成功，操作者须全程现场看护。

## 一条任务启动命令

在开发机终端运行（不是 Go2 板端，也不是 Docker 终端）：

```bash
cd /home/liuzeqi/EAI/main/Go2_Codebase/integration && ./run_mvp_repeat_cycle.sh --execute --confirm SUPERVISED_MVP_REPEAT --max-cycles 0
```

`--max-cycles 0`：完成投放、返回巡检区、行走寻找下一件黄色立方体，并重复。首次录制一轮完整演示时，可将末尾 `0` 换成 `1`；**一轮版到巡检入口即结束，不会继续行走巡检**。脚本只在本轮正常结束时才进入下一轮；任何安全门槛、相机、抓取、导航或投放失败都会停机，不自动重试。

此命令真实控制 Go2 和 D1，不能无人监管运行。录制前必须确认：Go2 在可寻找黄色立方体的巡检区且站稳；D1 空夹爪并处于 STOWED；物体、返篮路线、篮前、机械臂前伸路径和线缆均清空；遥控器与急停可用；开发机连接正确的 Go2 Wi-Fi；只运行一套地图定位，RViz 激光与地图稳定重合。不要同时开另一套 Nav2、探索、Sport 网关或视觉跟随。

## 开机定位：固定篮旁起点自动初始化

2026-10-08 已记录篮旁固定开机点，地图坐标约为 `x=-2.000 m、y=+0.124 m、朝向=+3.625°`，保存在 `integration/config/fixed_boot_pose.local.yaml`。这是**开机定位的初始估计**，不是返篮目标；已有篮前预停靠点和机械臂前伸姿态没有因此改变。每次开机请放在同一地面脚印位置、保持相同机身朝向。

在开发机另开“定位终端”执行以下命令，保持该终端运行：

```bash
conda deactivate 2>/dev/null || true
export UNITREE_NET_IFACE=wlp4s0 ROS_DOMAIN_ID=0
set +u
source /home/liuzeqi/EAI/go2/go2_ros2_nav/setup_go2_nav.sh
set -u
ros2 launch /home/liuzeqi/EAI/main/Go2_Codebase/integration/front_basket_localization.launch.py
```

在记录的起点启动时，程序自动给出初始位置，并等待至少八次新鲜的激光匹配结果、持续至少两秒。匹配结果须位于记录点附近且没有明显跳变；通过后输出 `FIXED BOOT LOCALIZATION READY`，无需再点 `2D Pose Estimate`。任务入口还会检查激光、TF 与实际匹配结果的新鲜度。

定位配置已允许机器人静止时继续匹配，最多每秒四次，避免旧版本因“尚未平移 0.02 m”而不修正朝向漂移。此次静止采样仍有几厘米和约一度的匹配波动，固定起点只用于粗初始化，最终投放距离由视觉停靠确定。

观察 RViz 激光仍与地图墙体重合，再在另一个“任务终端”运行上面的一条全流程命令。若定位已在运行，**不要重复执行定位命令**；只能有一套 `/map` 发布者。Go2 关机重启后应先在旧定位终端按 `Ctrl+C`，再从固定起点重新启动这一套定位。

如果此次从其他位置开机，或激光不重合，请停止这一套定位，关闭自动起点确认后重新运行：

```bash
ros2 launch /home/liuzeqi/EAI/main/Go2_Codebase/integration/front_basket_localization.launch.py use_fixed_start:=false
```

随后在 RViz 用 `2D Pose Estimate` 标出真实位置和朝向。程序不会自动知道机器人被搬到哪里；换地图或重新建图后必须重新记录固定起点，旧配置的地图哈希检查会拒绝沿用。

## 重启后 D1 容器不存在时：先启动，再恢复 STOWED

`--recover-stowed` **只连接已存在的 D1 容器，不负责创建容器**。如果板端刚重启，直接运行它会报 `No such container: unitree-d1-manipulation-arm64`；这不代表机械臂已经回到 STOWED。

先在开发机“任务终端”只读查看：

```bash
cd /home/liuzeqi/EAI/main/Go2_Codebase/integration
./run_integrated_real_task.sh --status
```

若显示 `D1 STOPPED`，在 Go2 站稳、有人托稳机械臂、空夹爪、回收路径及线缆清空、急停可用时，从开发机启动板端 **D1-only** 服务。它不启动 Go2 行走任务或前相机，但 D1 启动时可能自动调整关节，必须继续扶稳并看护：

```bash
ssh lzq@192.168.123.18 /home/lzq/Project/Go2_Codebase/integration/manage_go2_board_services.sh start --confirm REAL_ROBOT_READY --d1-only
```

启动脚本会等待 D1 Actions。如果输出 `D1-ONLY SERVICE READY`，可继续检查状态；如果输出 `D1 Actions are up, but the arm is not READY_STOWED / EMPTY / STOWED` 并以状态码 6 结束，**容器仍在运行**，这正是下一步恢复 STOWED 的情况，不要重复启动容器。如果是相机预检失败、容器未创建或其他错误，先查看板端日志，不要盲目重复发送机械臂目标。

确认容器已运行后，在同一开发机终端执行：

```bash
cd /home/liuzeqi/EAI/main/Go2_Codebase/integration
./run_integrated_real_task.sh --recover-stowed --confirm STOWED_MOVE
```

看到 `STOWED reached and Joint6 is fully open` 后，再核对实体夹爪确实为空。

```bash
./run_integrated_real_task.sh --arm-status
```

预期 `state: 1`、`payload_state: 0`、`canonical_pose: 0`。这之后才运行上方的全流程一条命令。若 D1 服务本来已运行，直接从状态检查和必要的 STOWED 恢复开始，无需再次启动容器。

## 一轮到底做什么

1. 前相机寻找并跟踪 `yellow_cube`；Go2 视觉对准/靠近。目标居中稳定 3 秒后，**按原固定值前进 0.20 m**，检查视觉和雷达转身净空，转约 97°，朝物体横移 0.18 m，再前进 0.10 m，趴下。上述固定行程此次没有改动。
2. D1 自动尝试一次 `GRASP_AND_CARRY`。成功持物则站起；失败时只有在 D1 实时状态及实体关节反馈均确认空爪 STOWED 后，才站起并走**同一条空载返篮流程**。状态不明、关节控制故障或未安全回收时整轮停止。
3. 关闭拾取阶段的运动发布者，Nav2 低速回到保存地图中的黄色篮子预停靠区域，再关闭 Nav2 运动发布者，把控制权交给前相机视觉停靠。
4. 视觉停靠以篮子前沿近端深度不大于 0.35 m、可靠偏角不大于 5°作为完成条件。仅看到黄色局部而没有可用控制深度时**不会当作停靠成功**。如果在地图预停靠点视野过近：连续 4 帧看到近端深度不大于 0.40 m 的局部黄色篮沿，或虽能看到完整篮子但离得太近、无法安全原地转正；或者连续 8 帧没有有效深度识别；且后方有唯一、新鲜的激光扫描和足够净空，Go2 最多低速后退 **0.15 m** 一次，再重新转向/识别。后方不明、太近、里程计异常、超时或再次无法识别，立即停机，不进入投放。不能靠“颜色像黄色篮子”单独授权前进或松爪。
5. 停靠成功、Go2 站稳后，D1 先对固定 `base_link (x=0.70, y=0.01, z=-0.225) m` 做 plan-only，再前伸、张爪、回 STOWED。真实抓住物体时这是实际投放；抓取失败时执行**空爪同姿态演示**，不会将其记为真实投放。
6. D1 为空爪 STOWED 后，Nav2 回巡检入口。`--max-cycles 0` 随后在限定区域行走巡检；只读前相机连续 3 帧发现深度验证的黄色立方体，先停巡检并退出 Nav2 运动发布者，再开始下一轮视觉拾取。180 秒找不到目标则停机。`--max-cycles 1` 在巡检入口结束。

## 运行时怎么看、怎么停

- 全流程终端会显示当前阶段和日志路径，前相机窗口会显示视觉跟踪/篮子停靠。`[LIVE] state=search` 只是视觉流水线状态，不等于 Go2 此刻正在按该行执行转向；以网关阶段日志和现场运动为准。
- 正常中止：在启动命令所在终端按 `Ctrl+C`，等待 `Local motion processes stopped` 或相应 StopMove/避障恢复输出。紧急危险用实体急停。
- 本轮日志在 `integration/output/integrated_supervisor/日期时间/`。重点看 `gateway.log`（找物、转身、D1 抓取）、`drop_return_navigation.log`（Nav2 返篮和视觉停靠）、`drop_return_client.log`（D1 前伸/投放）。篮子视觉每帧明细在 `integration/output/autonomous_basket_docking/日期时间/docking.jsonl`。
- `control_near=n/a` 表示控制器不信任当前局部视图，**不代表原始深度一定没有数据**。后退恢复只有在后方激光与里程计安全门槛都满足时才会触发；否则停机。
- `fresh synchronized wrist RGB-D frame is unavailable` 表示 D1 腕部相机没有给抓取算法新鲜同步帧。空爪安全回收后可继续录制空载闭环，但这不算抓取成功。

## 当前验收边界

2026-10-08 定位专项验收：Go2 静止，无运动命令；重启定位后未点击 RViz，程序从记录的起点自动初始化，输出 `FIXED BOOT LOCALIZATION READY`，并通过 `check_return_localization.py`。检查时地图位姿约为 `(-1.961, +0.106, +5.4°)`。这验证了固定起点的自动初始化及持续匹配，不代表本次重新验收了拾取、返篮或投放运动。

2026-09-28 的实测：找黄色立方体、固定前进、横移、趴下、抓取失败后的空爪安全回收、站立、Nav2 到篮前预停靠位均到达；当时篮子只剩右侧局部、`raw_near≈0.34 m`、`control_near=n/a`、偏角约 20°，视觉停靠超时，因此**未执行前伸和巡检循环**。本次新增的有后方净空约束的单次倒退恢复已通过离线测试，尚待有人监管的真机验收。不要把离线测试或空爪演示描述为整条真机成功。

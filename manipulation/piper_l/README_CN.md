# PiPER-L 垃圾拾取任务适配项目

**当前操作入口（2026-11-13）：[PiPER-L视觉抓取操作手册](docs/DESKTOP_OPERATOR_MANUAL_CN.md)。** 启动、恢复、三类物体运行、异常处理及关机步骤以该手册为准。以下带日期的内容为开发记录。

**2026-11-13 动态观察J5贴边目标修正**：观察IK终点和完整路径保留2°关节余量，视觉求解的IK终点直接交给MoveIt，避免再次选到贴边分支。本次失败数据的新目标J5约61.05°，独立61状态碰撞检查通过；936项离线测试通过。未放宽到位/停滞门槛，未执行实机。详见[诊断与修改](docs/J5_OBSERVATION_BOUNDARY_20261113_CN.md)。

**2026-11-13 碗基线最终核对**：原D1服务器将运行库默认推理尺寸960覆盖为640，之前迁移遗漏了这一覆盖。碗现固定使用正式 `mcislab_trash_collect.pt`＋全幅640；两个粗观察失败帧和一个近距错分类帧均离线通过，近距几何定位通过。此前改用开发模型的方案已被替代；没有旋转输入或改写类别。见[完整checkpoint与参数核对](docs/BOWL_CHECKPOINT_BASELINE_20261113_CN.md)。

**2026-11-13 后续失败排查状态**：观察阶段已与空载返回包络限制分离，西葫芦实际数据重规划及513状态碰撞检查通过；CAN双时钟采样改为测量映射误差。927项测试通过。**正常冷启动的首目标控制器基准跳变尚未根治**，记录中的越界启动姿态现于使能前阻断；不能据此前“自动使能通过”声明自动回零已验收。详见[当前问题说明](docs/COARSE_ENVELOPE_AND_BOOT_20261113_CN.md)。

**2026-11-13 碗俯视识别与运动监控修正**：碗明确绑定已有 `paper_objects_dev_best.pt`，新俯视与旧画面回放均通过原D1粗筛选；黄方块模型不变。移动速度核验按参考运动量区分静止与转场，持续异常仍暂停并受限退出。详见[两次失败原因与修正](docs/TWO_FAILURES_20261113_CN.md)。本次未操作实机。

**2026-11-13 普通上电恢复入口**：原 `recover` 命令现支持正常静止上电失能与健康保持两种状态，自动检查、使能和回零，不要求输入承托/移手；正常分支禁止复位和自动重试，电子停止等异常仍阻断。操作条件见[手册第3节](docs/DESKTOP_OPERATOR_MANUAL_CN.md#3-恢复初始准备姿态)。本次仅离线验证，未发送硬件指令。

**2026-11-13 零位误报与提速**：修正携物收回0°末端的电机量化边界误判；视觉精定位复用模型、逐帧重新分析；空载参考速度提高到8°/s，携物及接触阶段速度保持。888项离线测试通过，尚待实机验收。见[原因与修改](docs/STREAM_ZERO_AND_SPEED_20261113_CN.md)。

**2026-11-13 正向与左右俯视流程更新**：正向零位启动，通过 `--side left/right` 或终端回答交接方位，直接进入对应侧俯视后才检测目标，再动态精定位和抓取。携物收回、空载返回均以正向零位为目标。877项离线测试通过，左右初始路径、三类携物及空载返回模型检查通过；新流程尚未实机验收。详见[本次修改及验证](docs/FORWARD_SIDE_HANDOFF_20261113_CN.md)。

**2026-11-10 最新速度监控修改**：正常5%抓取已将固定25°/s单帧退出改为按参考速度、位置预算及独立电机报文时间戳判定；孤立可疑帧先暂停推进，持续异常或即时边界超限仍终止任务。详见[反馈速度适配说明](docs/FEEDBACK_VELOCITY_POLICY_CN.md)。19:29实机停止后保持成功，但速度尖峰未根治；本次监控修改只做离线验证，尚未实机验收。

**2026-11-10 正常程序修复交付**：见[最新自行运行手册](docs/DESKTOP_OPERATOR_MANUAL_CN.md)。已修复点云裁剪导致的法向不稳；独立RGB-D点链重算达到原3mm/1°阈值，未修改标定数值、放宽阈值或使用固定桌面回退。默认5%正常档，按当次静止目标动态定位、抓取、抬升核验和原位放回；运输CARRY姿态暂不执行。不同次任务可换位置，同一次中目标不动。历史实机证据与本次离线验证分别记录，新完整实机周期仍待验收。下方旧状态按日期保留，以本段和手册为准。

**2026-11-10 三类与速度适配状态**：以[最新操作手册](docs/DESKTOP_OPERATOR_MANUAL_CN.md)为准。三类已接入同一执行流程，正常档默认请求5%、保留1%调试与恢复；691项离线测试通过。碗/西葫芦九阶段为合成场景模型验证，尚未实机验收，5%也未实测。传感器法向检查仍未通过，正常抓取不会越过该阻断。本轮不修改标定或伪造硬件资格。下文按日期保留的旧入口范围不是当前实现说明。

**2026-11-06 后续修正：恢复 D1 实时支撑面流程**。以[本次实现和验证记录](docs/D1_LIVE_SUPPORT_MIGRATION_20261106_CN.md)为准：正常任务不再使用历史固定桌面、65mm范围或姿态凸包；逐帧从当前 RGB-D 拟合支撑面，保持原视觉闭环与连续执行。664项回归通过，新九阶段340状态离线碰撞检查通过。默认纯传感器标定仍未通过跨姿态验收，因此正常命令当前在运动前明确阻断；未操作实机，也未修改原标定数值。

**2026-11-06 D1 流程与跨姿态几何复核**：见[源码对照、修正及未通过的物理验证](docs/D1_FLOW_GEOMETRY_REVIEW_20261106_CN.md)。已分离粗/精定位、恢复 D1 射线求交逻辑、提前检查精观察标定有效性。历史近距图像重算及九阶段344状态模型碰撞检查通过；现有跨姿态数据仍有4.10mm角点、2.13°方向偏差，未扩大65mm/5°旧标定域，也未应用未经验证的新配置。本轮未操作实机。14:36正常自动入口已有成功日志及用户完成反馈；本次几何修改另需物理验证。

**2026-11-06 正常自动抓取入口更新**：黄方块正常任务已取消人工量高、闭爪后输入和有限下降停止注入；自动使用已核验工作台标定、实时反馈与抬离后RGB随动判据。145项相关离线回归通过；本次失败轨迹9阶段、340状态真实MoveIt检查通过。新自动版本尚未重新完整真机验收。当前命令与接续方法见[桌面操作手册](docs/DESKTOP_OPERATOR_MANUAL_CN.md)。

**2026-11-06 当前自行操作入口：先看[桌面抓取操作手册](docs/DESKTOP_OPERATOR_MANUAL_CN.md)。** `bash run_desktop.sh`统一相机、只读状态、受支撑恢复、三类真实识别检查和黄方块受监督抓取周期。黄方块底层阶段已实机完成携物收回、返回放回且用户确认无滑脱/碰撞，见[本次验收记录](docs/CARRY_RETURN_ACCEPTANCE_20261106_CN.md)；新的整合入口仅完成离线回归，尚未重新真机验收。碗/西葫芦只开放真实感知几何检查，完整实机抓取后端仍未接通，不启动Go2或D1。下方按日期保留的“尚未抓取”等描述属于历史进展，以本段和新手册的当前边界为准。

**2026-11-02 原D1黄方块流程接续**：[动态规划、分阶段接触、夹爪适配及轨迹执行问题](docs/D1_CUBE_MIGRATION_20261102_CN.md)。新观测生成路径、九阶段盒体模型回放通过；真实夹取尚未完成。单轴连续恢复已验收，多轴PTP合并入口因偏离规划线封锁，时间插值轨迹后端待短测。

**2026-10-27 桌面真实数据迁移联调**：[数据链、支架模型、完整规划与第20步保护修复](docs/TABLETOP_MIGRATION_20261027_CN.md)。已完成真实黄方块识别、手眼转换和带相机/支架/桌面的规划；真实抓取及抬升尚未完成。

**2026-10-24手眼标定已完成实机采集并通过独立样本数值验证**：[结果、坐标关系及复现说明](docs/HAND_EYE_20261024_CN.md)，[可供坐标转换使用的标定文件](config/hand_eye_20261024.json)。9组拟合、3组独立验证、1组回位；尚未完成夹爪TCP与实际抓取精度验证。

接续：[原厂夹爪TCP初值、图像投影及实测准备](docs/TCP_PREPARATION_20261024_CN.md)，厂家几何初值142.5mm，尚未当作实测TCP使用。

2026-10-24：[重启后回零、J1左转90°及同步数据采集记录](docs/RESTART_RECOVERY_20261024_CN.md)；[实时标定相机页面与摆放说明](docs/CALIBRATION_VIEWER_CN.md)。手眼多姿态解算及独立样本数值验证已完成，物理抓取点精度另行验证。

**2026-10-23最新实机结果**：[Linux归位与10秒空载静态保持已通过](docs/ZERO_HOLD_ACCEPTANCE_20261023_CN.md)，用户确认退出后仍保持、无接触。仅限当前桌面受控范围；任务抓取及三轮实机后端尚未开放。

后续：[Linux夹爪90/95mm空载小幅开合已通过](docs/GRIPPER_ACCEPTANCE_20261023_CN.md)。[约60mm魔方有支撑夹住、保持3秒、松开已完成](docs/SUPPORTED_CUBE_20261023_CN.md)，用户确认正常夹住及松开；未进行抬升。

相机迁移：[腕部D435i真实RGB-D采集与原模型推理已接通](docs/WRIST_RGBD_MIGRATION_20261023_CN.md)，含采集命令、实测内参和原始记录；当前零位取景朝向房间，尚需观察姿态及手眼/TCP标定。

当前阶段汇报：[PiPER-L接入与抓取迁移进度](docs/PROGRESS_REPORT_20261023_CN.md)，含实机已完成项、已修正问题和后续里程碑。

新增：[真实反馈采集与超时监控](docs/FEEDBACK_MONITOR_20261023_CN.md)。被动 CAN 采集已做 10 秒实机验证；动作后端仍未开放。

**任务动作后端仍未开放**：[生命周期修订与离线验证](docs/LIFECYCLE_OFFLINE_20261023_CN.md)。两个早期单度动作脚本仍封锁`--execute`，只读状态查询保留；新增桌面归位入口只限上方已验收的1%准备/逐步归位范围，不代表抓取任务或任意姿态恢复已开放。

2026-10-23 Windows基础验收后的Linux接续：[环境检查、只读启动与最小实机验证](docs/LINUX_RESUME_20261023_CN.md)。当前CAN接口需要本机sudo启用，未将历史状态当作本次实机结果。

**已到货后的硬件操作请先看：[PiPER-L＋夹爪桌面组装与首次测试](docs/ASSEMBLY_AND_FIRST_TEST_20261022_CN.md)**。该文档依据2026-10-22用户提供的PiPER-L手册与配件清单，不启用真机后端。采购清单另有Dabai相机结构件，实际相机尚待核对；下文旧离线配置中的D435i假设不自动代表本次实物。

配置：AgileX Robotics（松灵）**PiPER-L + 原厂平行夹爪 + 现有 D435i**。独立目录，不替换现有 D1，不改 Go2 当前启动命令。2026-10-16，软件离线适配 v0.1。

## 已完成与边界

| 内容 | 当前状态 |
| --- | --- |
| 官方 PiPER-L 六关节模型、限位、原厂夹爪与碰撞 STL | 已固定官方版本和许可证，非普通 PiPER 模型 |
| RGB-D 类别锁定、方块/碗/西葫芦几何估计 | 显式复用现有 ROS 无关感知接口，不复制权重或相机驱动 |
| 方块四向候选、西葫芦横向闭爪、碗沿八向候选 | 已迁移为与机械臂无关的 TCP 几何候选；尺寸/距离参数仍需实测 |
| 正逆运动学、坐标变换、关节名及夹爪接口映射 | 已实现并离线验证；没有使用 D1 关节角/外参 |
| 三类各一轮、先发现先处理、空抓继续、控制故障停止 | 已通过 mock 状态机及故障注入测试；不是物理仿真或真机三轮 |
| 官方碰撞网格下拾取路径规划 | 三类合成场景各通过预抓取、直线下降、抬升及返回；未执行 |
| Go2/D435i 安装碰撞、手眼、TCP、真实收拢/携带姿态 | 未知，配置留空，到货后标定，不能套用 D1 |
| 真机执行后端、旧 Go2 网关到新臂的 ROS Action 连接 | **尚未启用/完成验收**；当前不接实机，配置开关不能解除这一限制 |

本版目标是提前解决接口、几何、状态机、模型与规划的可移植部分，而非承诺到货后零调试或仅改一个角度即可实用。抓取精调、真实夹持判据和负载运动仍必须实机验证。

## 快速使用：不需要机械臂

### 到货前准备包与一键自检

2026-10-18 新增：D435i [可调支架参数化原型](hardware/camera_mount/README_CN.md)，包括 STL、四档俯角、孔量规和预览。机械臂端未测量，不是即装即用件；旧 D1 相机外参不迁移。MT7612U 无线准备工具在 [integration/hardware/wifi](../../integration/hardware/wifi/README_CN.md)，尚未部署/切换网络。

```bash
bash run_preparation.sh selfcheck
# 已激活含 MuJoCo 的环境时，包含三类全部六种顺序的物理回归：
bash run_preparation.sh selfcheck --physics --output output/my_acceptance.json
```

新增 TCP 平移/安装外参/手眼解算、离线 RGB-D 格式及反投影校验、关节轨迹与反馈终点检查，以及不同轮次故障测试。所有工具不连接机器人，结果不自动写入实机配置。格式、命令、待实测记录表和未完成边界见 [到货前准备工具手册](docs/PREPARATION_AND_TOOLS_CN.md)。

### 与旧 D1 类似的 Go2 趴姿＋背部新臂 MuJoCo 物理场景

本机已有 MuJoCo 环境可用（当前名为 `trash_collection`，仅示例；启动脚本使用调用者激活的 Python，不硬编码环境）。

```bash
conda activate trash_collection
cd /home/liuzeqi/EAI/main/Go2_Codebase/manipulation/piper_l
bash run_mujoco.sh --class-name all --loop
```

观看全部六种顺序、共 18 次有限演示（完成后保留窗口，不再重置循环）：

```bash
bash run_mujoco.sh --all-orders
```

窗口左上角显示 `GROUP 1/6`、`ATTEMPT 1/18` 和当前动作；每组三次之间不重置，每组完成后才重置物体。结果逐次保存到 `output/physics_18_attempts.json`。提前关窗会记录中断，不当作 18 次完成。仍是固定 Go2 趴姿、暂定安装、使用物体真值的仿真。

关闭窗口或终端 Ctrl+C 结束。单类用 `--class-name yellow_cube` / `zucchini` / `bowl`；仅观察模型可用 `--scene-only`；无窗口验收用 `--headless --class-name all`。仿真物理测试：`python -m pytest -q tests/test_physics.py`。

这一次是真正的 MuJoCo 重力、双指接触和自由物体实验，不是 RViz 插值动画。复用旧 D1 的 Go2 官方趴姿外观、物体材质/接触代理及篮子场景 API，不复用 D1 控制、关节角或安装外参。三类连续测试均实际夹起落篮，详见 [组合物理场景记录](docs/GO2_MUJOCO_20261016_CN.md)。

**边界必须保留**：Go2 与旧版一样是固定趴姿运动学平台，不模拟四腿控制、趴下过程、背载平衡或行走；新臂安装/相机/力控/摩擦为仿真假设，不是到货标定。控制使用物体真值而非 YOLO/D435i 感知闭环。物体没有 weld 或“吸附”；抓空时仍可演示后续动作，但结果会明确失败。循环模式只在整套结束后显式重置场景，并非通过重置制造抓取。配置独立在 `config/mujoco_scene.json`，不写入 `config/task.json` 的真机标定。

### 直接打开能看到动作的 RViz 预览

```bash
cd /home/liuzeqi/EAI/main/Go2_Codebase/manipulation/piper_l
bash run_visual_demo.sh
```

一条命令启动隔离域 51 的规划器、RViz 和合成关节播放。约十秒后，三类目标各自的预抓取→下降→抬升→前方放置点→返回整段规划都通过，才开始循环播放；任一段失败不播放半套路径。窗口显示目标类别/阶段，鼠标拖动旋转、滚轮缩放，终端 Ctrl+C 关闭整套预览。不要与另一套本项目离线规划器同时启动。

这是 **MoveIt 规划轨迹动画，不是接触动力学仿真**：夹爪保持张开，不模拟夹持/摩擦，不让物体吸附或随夹爪运动；不含 Go2 行走。地面、物体和篮子是明确的示意 Marker，不参与当前碰撞场景。速度为预览插值速度，不是已验证的实机速度。本次实测完整三类循环约 33 秒，轨迹保存于 `output/preview_plans.json`。用于预览的放置 TCP 为 `[0.35,0,0.15]m`、朝下且闭合轴取 +Y；此前合成放置点因高度/朝向不可达已替换，未修改真机参数。

### 无界面的逻辑与运动学测试

在开发机打开终端：

```bash
cd /home/liuzeqi/EAI/main/Go2_Codebase/manipulation/piper_l

# 三类离线逻辑回放，无 ROS/CAN、无机器人运动
bash run_offline.sh demo

# 模拟碗未抓到：仍安全收拢、返篮和模拟放置
bash run_offline.sh demo --miss-class bowl

# 故障注入：必须非零退出，不自动重试、不伪装空抓成功
bash run_offline.sh demo --fault-phase carry

# 官方 PiPER-L 模型 FK/IK 数值回算，不含碰撞结论
bash run_offline.sh kinematics

# 列出未完成标定，预期退出码 2（不是项目启动失败）
bash run_offline.sh readiness

# 单元测试（使用当前 Python；不要求根目录安装）
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q tests
```

依赖见 `requirements.txt`。本机使用已有 NumPy/SciPy/OpenCV/pytest；本次没有全局 pip/apt 安装。换电脑时应在独立环境安装，不覆盖旧 D1 环境。`run_offline.sh` 只把本项目与明确依赖的现有感知源码目录加入子进程路径，不设置根目录共享包注册。

## 官方网格下 MoveIt 规划（无硬件）

需要本机 ROS 2 Humble、MoveIt/OMPL/KDL/xacro/robot_state_publisher，首次缺网格时运行 `bash fetch_model_assets.sh`。该脚本只下载固定版本官方资源，不执行厂家安装脚本、不安装驱动。

终端一：

```bash
cd /home/liuzeqi/EAI/main/Go2_Codebase/manipulation/piper_l
bash run_moveit_offline.sh
```

终端二：

```bash
cd /home/liuzeqi/EAI/main/Go2_Codebase/manipulation/piper_l
bash run_plan_only.sh --target-class yellow_cube
bash run_plan_only.sh --target-class zucchini
bash run_plan_only.sh --target-class bowl
```

结束后在终端一按 Ctrl+C。启动脚本使用 localhost 和 **ROS_DOMAIN_ID=51**；本项目创建的合成关节源也强制检查域 51。不会启动 CAN、SDK、真机驱动或轨迹控制器。MoveIt 轨迹执行关闭，执行 Action capability 禁用，客户端只发 `plan_only=True` 或无执行的 Cartesian service。不要将脚本改成 Go2 正式运行的域 0，也不要在域 51 启动实机驱动。

规划场景包含官方机械臂与原厂夹爪网格及上游碰撞排除表；TCP 轴向偏移 0.20 m 是**明确标记的合成测试值**，不声称它是实测指尖位置。场景不含实测 Go2、D435i、地面、物体/夹持物碰撞。下降和抬升按 5 mm 步长、碰撞检查、笛卡尔完成率至少 0.999 验证，返回也须完整规划。没有执行夹爪开合、附着物体或动力学仿真。测试结果不能当作整机可执行路径。

`examples/three_objects.json` 是合成输入，不是当前房间/物体实测位置；mock 三轮成功与 MoveIt 单类路径通过是两项不同证据。

## 迁移时保留什么，不保留什么

保留：同一组类别和感知模型、类别约束、mask/深度几何拟合、重力朝下抓取、候选排序前先验证后续下降的设计、预抓取→下降→合爪→抬升→携带→返篮→释放→收回的任务边界。

不保留：D1 `Joint0..Joint6` 命名及角度、固定腕约束、旧观察/收拢姿态、旧臂长度与手眼、60°侧向动作、假定同一 TCP/夹爪开度/载荷能力。PiPER-L 为 `joint1..joint6`，夹爪为 `gripper`；其六个腕/臂关节正常参与规划。

PiPER-L TCP 约定为任务坐标 +Z 指向物体、+Y 为夹爪闭合方向。实际法兰→TCP 旋转/平移必须用标定矩阵转换，不能认为旧 D1 TCP 正好与新臂法兰重合。原厂 URDF 中完整夹爪开度为 `gripper`，两指 mimic 为 ±0.5 倍，不能把单指行程当成总开度。

## 目录

```text
piper_l_task/           几何策略、模型、接口校验、状态机、只规划客户端
config/task.json        型号与待标定项；实机执行关闭
examples/              明确标记的合成场景与规划请求
vendor/                官方固定版本模型/碰撞网格/许可证/来源清单
tests/                 状态、几何、反馈、异常与接口回归
docs/ARRIVAL_CHECKLIST_CN.md  到货前后任务边界与验收顺序
docs/VALIDATION_20261016_CN.md 本次实际测试证据及未验证项
```

官方依据：[ROS2 驱动](https://github.com/agilexrobotics/agx_arm_ros/tree/cf618ec0978d4e410728c2bdaf9ecf3b2e5e0252)、[模型](https://github.com/agilexrobotics/agx_arm_urdf/tree/680fa925cd00db7e2628563d2edc5540963045de)、[MoveIt 文档](https://github.com/agilexrobotics/agx_arm_ros/blob/cf618ec0978d4e410728c2bdaf9ecf3b2e5e0252/src/agx_arm_moveit/README_EN.md)。版本和校验见 `vendor/SOURCES.json`。
# 重启恢复入口

重启下垂后的自动检查、准备、逐步回零和保持命令见[Linux 一条命令恢复](docs/ONE_COMMAND_RECOVERY_CN.md)。新入口真机验收状态以该文档为准。


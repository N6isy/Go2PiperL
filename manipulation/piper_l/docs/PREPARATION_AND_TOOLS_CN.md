# PiPER-L 到货前准备包与到货操作

本包独立于 D1，不更换现有 Go2 网关，不启动 ROS/CAN/SDK、不上电、不使能、不发送关节或机身命令。仿真/合成数据通过不等于实机验收。所有新工具使用当前激活环境的 Python。

## 1. 一条命令复查软件

```bash
cd /home/liuzeqi/EAI/main/Go2_Codebase/manipulation/piper_l
bash run_preparation.sh selfcheck
```

包含固定版本模型 XML 校验、11 个 STL 清单/当前哈希、运动学、三类策略、类别锁定、六种发现顺序、抓空继续、各轮故障停止、反馈新鲜度、标定数学、轨迹和 RGB-D 记录校验。不联网下载。STL 哈希是当前本地快照，并非额外的上游签名证明。

完整物理回归：本机已建立 `.venv-preparation`，只在这个新环境安装 SciPy 1.14.1 和 OpenCV 4.10，继承现有仿真环境的 MuJoCo 等依赖，没有修改 `trash_collection` 的包。旧环境的 OpenCV 5 不提供本工具所用手眼接口。切换到这个环境：

```bash
source .venv-preparation/bin/activate
bash run_preparation.sh selfcheck --physics --output output/my_acceptance.json
```

`--physics` 显式要求 MuJoCo，缺少时失败而不是静默跳过；运行三类六种排列的接触抓取/投放。无 GUI，不停止用户的演示窗口。报告同时保留实机未完成项；软件检查通过时 `hardware_ready` 仍为 false，这是正常的边界，不是启动失败。输出文件必须是新路径，拒绝覆盖旧报告。

换电脑时，在本项目下建立新的 Python 3.10 虚拟环境，再安装 `requirements-preparation.txt`，不依赖此机器的 Conda 绝对路径；不能直接复制 `.venv-preparation`。已有 `trash_collection` 本身缺 SciPy，不能只激活它就声称全套自检环境齐备。所有启动脚本仍使用调用者激活的 Python。

## 2. 到货先填记录，不直接运行任务

复制 `config/arrival_measurements.template.json` 到自己的记录目录，逐项填写铭牌、固件、CAN 适配器、厂家确认的供电/波特率、总重量/重心、固定件、急停、断电保持力、线缆净空和标定证据。禁止凭同名 PiPER 参数猜 PiPER-L 配置。

顺序：供电/安装核对 → 有人托稳的单轴低速验证 → 夹爪总开度/反馈 → TCP/安装/手眼标定 → 实测碰撞场景 → 空载单轮 → 空载三轮 → 真实拾取投放。原厂驱动可能自动使能/初始化；到货前未生成或执行实机启动脚本。

## 3. 标定工具

统一约定 `A_from_B` 将 B 中的点转换到 A，长度为米。输入 JSON 要求 `schema_version:1`、`units:"m_rad"`。输出只生成候选报告，**不修改 config/task.json，不标记实机已验证**。残差门槛 3 mm 是初始软件门槛，必须结合实际抓取误差再定。

```bash
bash run_preparation.sh calibrate --input records/hand_eye.json --output output/hand_eye_candidate.json
```

三种输入：

| kind | 输入字段 | 输出与限制 |
| --- | --- | --- |
| `pivot_tcp` | `base_from_flange`: 至少 6 个 4×4 矩阵 | 固定指尖点，绕多个轴改变法兰姿态；只估 TCP 平移，不能凭此确定 TCP 朝向 |
| `mount` | `arm_points_m`、`go2_points_m`: 对应的至少 4 个三维点 | 拟合 `go2_from_arm`；测量点须充分展开、不共线，拒绝退化样本 |
| `hand_eye` | `base_from_flange`、`camera_optical_from_board`: 各至少 8 个同步矩阵 | 固定标定板和 Go2，机械臂多轴转动，估计 `flange_from_camera_optical` |

手眼使用 OpenCV PARK 方法，方向遵循 [OpenCV 官方 calibrateHandEye 文档](https://docs.opencv.org/4.10.0/d9/d0c/group__calib3d.html)。机器人输入必须是**法兰**，不是夹爪 TCP；相机输入是 optical_from_board，不是反过来。Go2 不能在标定中移动或改变趴站姿态。同步、棋盘格角点/PnP 和机器人姿态采集目前仍由到货现场提供；本工具不是相机采集程序。

`examples/calibration_template.json` 故意为空，直接运行会拒绝。解算前留出独立验证姿态，不要全用于拟合。解算后在独立数据上计算 `base_from_flange @ flange_from_camera_optical @ camera_optical_from_board`，检查标定板位置和朝向是否仍固定；再用实测点做端到端验证。当前报告给出训练残差和“仍需留出验证”，不会仅凭低残差自动放行。

独立验证也可用同一命令：输入 `kind:"hand_eye_validation"`，填入候选报告的 `flange_from_camera_optical`、`base_from_board_fit`，再填至少 3 组**未参与拟合**的 `base_from_flange`、`camera_optical_from_board`。工具对照原拟合的标定板位姿计算位置/角度残差，不重新拟合；仍须操作者确认数据确实独立、机器人和标定板未移动。

TCP 朝向、真实 Go2 外参、相机外参必须分开测，不能把 MuJoCo 的暂定安装值复制过去。

## 4. 相机记录格式检查

准备 `records/pair.npz`：`color_bgr` 为 uint8 H×W×3，`depth_u16` 为 uint16 H×W；后者保存原始深度，不保存渲染色图/JPEG。配套 JSON 见 `examples/rgbd_metadata_template.json`，需填该帧对的真实内参、深度比例和时间戳。

```bash
bash run_preparation.sh rgbd --input records/pair.json --record records/pair.npz --pixel 320 240
```

检查颜色/深度尺寸、对齐目标、编码、帧名、时间差（≤30 ms）、内参和深度比例，输出所选像素在相机 optical 系的三维坐标。只支持已校正无畸变的彩色内参，不把原始畸变图当校正图；无效深度/不支持的坐标系直接失败。**这不是新的目标识别闭环**，已有类别锁定/几何拟合的复用测试另行保留。实机取帧超时、USB3 协商、D435i 带宽和板端资源问题仍需真实设备采集验证。

## 5. 轨迹与反馈验收

```bash
bash run_preparation.sh trajectory --input records/trajectory.json
```

JSON 格式：

```json
{"joint_names":["joint1","joint2","joint3","joint4","joint5","joint6"],
 "points":[
   {"positions":[0,1,-1,0,0.2,0],"time_from_start_s":0},
   {"positions":[0.02,1,-1,0,0.2,0],"time_from_start_s":1}
 ]}
```

角度 rad，时间 s；检查关节名称/数量、官方限位、有限数、严格递增时间、相邻点跳变、缩放后的 URDF 速度。该例只是数值格式示范，不是已做碰撞检查的可执行关节命令。加速度、控制器插值、起点实测一致性和碰撞仍须另验。

`execution_checks.EndpointMonitor` 为未来执行器提供纯函数式测量判据：需要源序号/时间持续更新、六关节实际误差在阈值内并保持一段时间；接收时间新但源数据旧、重复帧、控制器故障、反馈断档均不能直接宣告完成。默认误差约 2°、保持 0.3 s、最大反馈年龄 0.5 s，均为待实机校准值。**目前没有接上真机 Action 执行器**，工具不伪造 Action 成功、急停或原始 CAN 新鲜度。

## 6. 保留与尚未完成的边界

已准备：官方模型/运动学、三类候选、完整规划预览、固定趴姿 MuJoCo 接触验证、离线状态机、标定解算、记录/轨迹/反馈校验、故障回归和一键报告。

本次审查还修正了离线状态机的两处缺口：张爪未确认不能继续下降/宣告释放；轮间巡检交接异常也必须调用停止，而不仅在单轮抓取内部异常时停止。它们是 PiPER-L 离线适配代码的修复，不声称旧 D1 真机曾发生或已同步修复。

仍需到货完成：支架设计的实测尺寸和结构/载荷审查，TCP 朝向/手眼/安装标定，D435i 新安装下的视觉闭环，真实夹持证据，控制器/固件/取消/急停验证，官方驱动适配执行器，以及 Go2 正式网关到新臂的实际 Action 连接。Go2 四腿趴站与负载行走未在本 MuJoCo 场景仿真。

旧 D1 正式流程不受影响。不要通过改 `allow_hardware_execution` 或复制仿真姿态来绕过这些未完成项。到货后按 [验收清单](ARRIVAL_CHECKLIST_CN.md) 逐项替换未知值，而不是重复开发离线部分。

# D1 → PiPER-L 抓取流程对照与几何有效性修正

**后续已按用户确认修正正常流程，见 [D1 实时支撑面迁移](D1_LIVE_SUPPORT_MIGRATION_20261106_CN.md)。本文件的局部域/凸包方案保留为当天早期诊断记录，不再作为正常抓取入口的设计。**

本轮仅修改代码、重放已有 RGB-D/CAN 记录和运行隔离 MoveIt。没有连接真实运动入口，没有使能、复位、松爪或下降。历史实机成功仍有效，但不能据此宣称新的位置已完成物理验收。

## 1. 原流程和迁移对应关系

| 环节 | D1 实现 | PiPER-L 实现及结论 |
| --- | --- | --- |
| 初始观察 | `pick_object_server.cpp::execute/observe` 调用 `ObserveTarget`；原版可以结合前视相机目标规划斜视位 | 本桌面任务按用户要求采用固定 `J1=90°、J5=15°、其他轴=0°` 粗观察位；`observe_start` 检查实际起点，不能照搬 D1 关节角。识别失败结束，不巡航搜索 |
| 粗定位 | `detect_target_server.py::_estimate_cube` 的 COARSE：拟合地面，掩膜中心射线与方块中间平面求交 | 原 `top_observation.coarse_hint` 使用深度点沿法向投影，不等价；已复用 D1 的 `undistorted_rays/intersect_rays_with_plane`，最后把物体中心转换成 PiPER 的顶面中心约定 |
| 动态俯视 | `pick_object_server.cpp::moveCameraTopDown`，目标加观察距离，经相机外参求法兰，再做 IK/MoveIt | `top_observation.camera_candidates`、`plan_top_observation.py` 已按当前目标生成相机、TCP 候选；距离/roll 是离线候选参数，不是多个视角巡航搜索。只执行选定且检查通过的路径 |
| 精定位 | D1 FINE/FINETUNE：刷新地面，轮廓射线投影到顶面，`fit_square_on_plane` | PiPER 已复用同一平面与矩形拟合函数；本次把深度筛出的顶面像素再投到已验证顶面，避免直接用带独立深度噪声的点拟合 XY |
| 预抓取 | `yellow_cube_pick_strategy.cpp::prepare`：四个对称 yaw、下游下降可达性、关节代价和 MoveIt 排序 | `strategies.candidates`、`plan_tabletop.ranked_candidates` 已动态生成；没有读取固定黄方块关节目标 |
| 视觉微调 | `YellowCubePickStrategy::fineTune`：重新采样、稳定性、相机相对夹指安全区、水平矫正、重新规划 | `D1CubeTask.fine_tune`、`run_cube_finetune` 保留 stop-and-look；两帧一致、4 mm 对齐、12 mm 单步和总预算是相对当前目标的约束，不是历史桌面坐标 |
| 下降/闭爪 | `confirmDescent` 从真实到位状态重新求下降，之后才 GRASP | `full_grasp_offline.build_proposal` 从实际关节及新目标计算；`BenchProtectedGrasp` 先下降再闭爪，开度、插入深度由物体/夹爪几何计算 |
| 抬升/携物 | D1 预检携物逃逸、附着估计盒、LIFT、CARRY、夹持验证 | PiPER 使用盒体接触模型、携物路线预检、实际闭爪反馈及抬升视觉随动检查；保留连续轨迹与反馈保护 |
| 放回 | D1 的独立 drop 任务负责放置；不是黄色方块策略内原生原位往返 | PiPER 的 `carry_return` 已按抓前保存的目标位置生成原位返回、放下、释放和退离；这属于用户要求的桌面适配 |

D1 的主要参考源码位于 `manipulation/src/d1_manipulation/`：`src/pick_object_server.cpp`、`src/yellow_cube_pick_strategy.cpp`、`src/observe_target_server.cpp`、`scripts/detect_target_server.py`、`python/d1_perception_adapter/core.py`。原实机配置在 `config/observe_target.yaml`。本轮没有修改 D1 源码和标定。

## 2. 65 mm／5° 到底保护什么

来源链为：

`local_table_reference.prepare` → `prepare_local_table_profile.py` → `workcell_table.derive/check` → `analyze_tabletop`。

它源于某一姿态的两次静止拍照与一次人工指尖到桌面测高，原始证据明确写着 `no moved-pose validation`。后来固定工作台配置继承了这一局部有效域。它检查的是 TCP 相对于历史参考姿态的位置和方向，既不是黄方块的允许位置，也不是机械臂 IK/碰撞范围。

D1 的相机夹指安全区是目标相对于工具的局部条件：移动工具后该安全区随机械臂一起移动。PiPER 的历史 TCP 锚点则固定在基座坐标系。这两者不可混为一谈。正常视觉流程虽然动态，标定证据仍是局部的，所以会在靠近后被阻断。

此外还有两个独立限制：`apply_near_depth` 仅使用约 209–269 mm 的已验证原始深度，以及相对于竖直向下最多 5° 的工具倾斜。这些传感器/标定条件不是本次历史锚点问题；不能通过扩大 65 mm 同时取消它们。

## 3. 本次修改

1. 分开粗、精定位：`analyze_tabletop --stage coarse` 只要求有效检测、深度及桌面，输出 `COARSE_VIEW_PROPOSAL_ONLY`，不要求先得到完整顶面矩形。完整抓取规划器拒绝把这种报告当作抓取几何。默认仍是 fine。
2. 粗定位与顶面投影恢复 D1 的射线求交语义；顶面中心和物体中心之间显式转换，不复制 D1 的绝对坐标、夹爪参数或关节角。
3. 新增 `workspace_geometry.check_table`，把标定有效性判断从任务目标判断中分离。没有新证据时保留旧局部域；越界明确报告 `GEOMETRY_VALIDATION_REQUIRED`，不再把它描述成目标不可达。
4. 新增跨姿态离线验证：冻结现有相机外参，不再拟合；以同一固定棋盘的全部角点比较不同机械臂姿态，并检查独立基座坐标测量。不能用同一组相机/FK 自己生成的“真值”证明自身正确。
5. 验证通过后，可生成单独候选 profile，通过现有 `--table-profile` 使用。有效覆盖来自实际采集姿态的联合位置/方向插值范围，不再是人为扩大历史中心半径。证据每次重算并校验源文件 hash；当前目标位置不作为验证输入。
6. 精定位 profile 已沿 `run_desktop_task → run_d1_top_observation → resume_cube_no_contact → run_tabletop_assessment → prepare_tabletop_hover` 传递。在执行粗接近前检查预测精观察端点，减少“已经靠近才发现局部标定无效”的情况。实际到位后仍重新拍照检查深度和桌面。

未修改 `workcell_table.py` 的历史范围或其原始校准数据；未将任何未验证标志改成 true。没有添加抓取前人工测高、闭爪后人工输入或停止故障注入。标准命令接口不变。

## 4. 已有数据的实际验证结果

### 跨姿态几何

`output/hand_eye_workpose_reliable_20261104/acquisition` 的 19 次采集（一个起点、18 次出站/返回采样），用当前冻结外参重新回算：

- 棋盘角点最大跨姿态偏差：**4.1028 mm**，阈值 3 mm。
- 棋盘方向最大变化：**2.1306°**，阈值 1°。
- TCP 实际平移跨度约 **31.66 × 25.19 × 2.82 mm**，主要是腕部激励，不能代替整个桌面抓取区的验证。
- 缺少独立基座坐标系下的棋盘测量，数值一致性也不能单独证明绝对 TCP 定位精度。

报告：`output/workspace_audit_20261106_final.json`，状态 `BLOCKED_CROSS_POSE_GEOMETRY`。工具按退出码 2 阻断，没有生成候选 profile，没有应用校正。

这些偏差说明“相机测量—手眼—关节/FK”定位链的跨姿态验证未通过；尚不能仅凭它断定相机外参是唯一根因。棋盘平整度、PnP 姿态、关节/FK 和同步等仍需结合独立测量区分。

### 位置变化数学回归

以成功任务 `desktop_run_20261106_143624_679683` 的近距观测为基础，分别测试原位、沿桌面左右/前后各 30 mm 的五种合成变化。观察目标和抓取目标随检测位置变化，现有局部 IK/矫正均在预算内达到 4 mm 对齐条件，并生成九阶段候选。

`output/d1_position_replay_20261106_migration_v2.json` 明确标记 `synthetic_target_offsets=true`、`recorded_replay=true`、`collision_checked=false`、`hardware_execution_permitted=false`。这不是五次新图像或五次实机抓取，不能用于估计实机成功率。

### 真实历史图像重算

在历史 RGB-D 图像副本上重新运行已有黄色方块模型及新投影方法，仍获得四个抓取候选，顶面中心相对旧结果约变化 **0.64 mm**。报告位于 `output/d1_migration_reanalysis_20261106_201320/analysis/report.json`。未覆盖原记录。

重算后的完整候选为九阶段 **125** 条机械臂几何指令，而旧记录为 124 条；这说明数量来自当前几何采样，不是固定执行清单。几何采样点与真实执行的 20 Hz 连续插值不同，不是逐度走停。

该候选已在隔离 MoveIt 中完成 **344 个状态** 的分阶段碰撞检查，九阶段均为 PASS、无无效状态：`output/d1_migration_full_collision_20261106.json`。结果仍标记 `BLOCKED_FOR_HARDWARE`：历史图像与离线碰撞通过不能代替当前现场、夹持和标定的物理验收。没有为让它通过而关闭碰撞或放宽接触条件。

历史粗观察图像独立重算为 `COARSE_VIEW_PROPOSAL_ONLY`，没有要求被画面边界截断的目标先通过精定位顶面拟合。其 D1 射线方法与旧法向投影得到的提示位置相差约 26 mm；这是不同粗定位方法的输出差异，不是精度提升的测量。该提示仍有 50 mm 不确定性包络，必须到位后重新精定位，不能直接用于下降。

## 5. 后续物理验证的明确边界

当前仍不能宣称“方块移到所有安全可达位置都能抓”。需要先让冻结定位链通过代表性姿态的角点一致性与独立绝对测量，采样覆盖实际使用的观察/预抓取姿态，包括平移、不同腕部方向和工作距离；保留拟合数据和独立验证数据的区分。固定平面拟合残差小，只能支持高度一致性，不能证明横向标定正确。

独立测量证据格式为 `INDEPENDENT_BASE_FROM_BOARD_MEASUREMENT`：`frame=piper_l_base`、`units=m_rad`、实际 `board` 几何、实测 `base_from_board`、`board_surface_above_table_m`、`max_point_uncertainty_m≤0.001`、`derived_from_camera_or_fk=false`，以及原始测量文档的 `source_sha256`。工具不创建虚构实测坐标，也不自动把审计结果应用到默认配置。

重新验证使用以下只读工具；新的输出文件名不能覆盖旧报告：

```bash
/usr/bin/python3 tools/audit_workspace_geometry.py \
  --batch output/hand_eye_workpose_reliable_20261104 \
  --output output/自行命名的几何审计.json
```

该命令重放现有数据，预期仍报告上述阻断。只有真实完成独立测量、跨姿态误差及覆盖验证后，才使用 `--physical-reference` 和 `--candidate-profile` 生成候选，并在验证期间通过 `--table-profile` 显式选择。不能编辑报告里的 status 来解除阻断。

正常任务仍使用：

```bash
bash run_desktop.sh run --object yellow_cube \
  --execute --confirm ATTENDED_PIPER_L_DESKTOP
```

现阶段旧 profile 只保留原已验证域；超出后会明确阻断。这是待补齐的标定证据，不是通过重复发送抓取命令能够消除的问题。本轮没有进行任何新的实机下降或夹持。

# 本地 D1 进度同步记录（2026-09-07）

## 同步基线

- 上游仓库：`git@github.com:Byter-s/Go2_Codebase.git`
- 上游分支：`main`
- 基线提交：`f982533e6302b07f6b81efabde91f44dd4d0c8ef`
- 基线说明：`feat(manipulation): integrate D1 arm pick-and-drop module`
- 新工作目录：`/home/liuzeqi/EAI/main/Go2_Codebase`
- 旧工作目录：已移动到 `/home/liuzeqi/EAI/_pending_cleanup_20260907`，可恢复但不再作为运行目录

后续开发以新工作目录和上游教程 `manipulation/deploy/README_CN.md` 为准。

## 从旧工作目录迁入的本地修复

1. MuJoCo 六个机械臂关节的位置执行增益由 `kp=50, kv=5` 调整为
   `kp=120, kv=8`，改善带载抬升时的跟踪能力。
2. `arm_controller` 的六轴目标位置容差调整为 `0.008 rad`，并增加配置契约测试。
3. 增加碗口平面圆拟合与遮挡场景测试，避免仅使用可见区域质心造成抓取点偏移。
4. 真机预检使用部署配置中的相机分辨率，不再把 `1280x720` 写死在启动文件中。

对应历史说明位于本目录：

- `simulation_joint_goal_tolerance_fix.md`
- `simulation_zucchini_loaded_lift_fix.md`
- `simulation_bowl_pick_fix.md`
- `real_machine_remote_camera_setup.md`

## 明确保留上游版本的内容

- 不修改受 Git 管理的 `src/d1_bringup/config/real_machine.yaml` 公共模板。
- 感知模型继续使用上游正式模型 `mcislab_trash_collect.pt`，不切回旧目录的
  `best.pt`。
- 不覆盖上游部署脚本、Dockerfile、教程和 Go2 集成代码。
- 本机硬件差异只写入被 Git 忽略的
  `src/d1_bringup/config/real_machine.local.yaml`。

## 当前本机配置

- 部署平台：`amd64`
- D1 接口：`enp3s0`（`192.168.123.162/24`）
- D1 控制器：`192.168.123.100`，连通测试通过
- D1 机械臂序列号：`D1095`，已在本机覆盖配置中启用仓库自带的个体关节限位
- RealSense：Intel RealSense D435I，序列号 `233622079350`
- 当前 USB 链路：USB 2.1
- 临时低带宽配置：彩色 `640x480`、深度 `640x480`、`6 Hz`

旧的独立 D1 SDK 构建目录保留到汇总仓库根目录 `D1-SDK/`，供
`manipulation/scripts/arm_maintenance.zsh` 使用；它是本机运行时依赖，不作为
上游源码改动提交。

USB 2.1 配置只用于当前数据线下的临时真机验证。更换合格 USB 3.x
数据线/接口后，应重新生成或编辑本机覆盖文件，恢复上游默认的 15 Hz
配置并再次运行 `./deploy/configure_d1_manipulation.sh --validate`。

## 验证结果

- `./deploy/configure_d1_manipulation.sh --validate`：通过。
- 感知、控制器和部署配置测试：`39 passed`。
- MuJoCo 模型测试：`13 passed`。
- `git diff --check`：通过。
- 上游公共真机模板：无本地差异。

## 运行时部署与真机预检结果

- 已构建镜像 `unitree-d1-manipulation:amd64`，持久开发容器
  `unitree-d1-manipulation-dev-amd64` 正常运行。
- 容器内 8 个 ROS 2 包构建成功；完整测试结果为 90 项、0 错误、0 失败。
- 板端 `d1-control.service` 已更新、启用并运行，发布版本为 `0.1.0`、协议为 `2`；
  旧 `marm_controller.service` 已停用。
- 板端更新前备份位于 `/home/ubuntu/d1-control-backups/20231123-035518`（板端时钟
  未校准，目录日期仅为板端生成值）。
- 第一次预检使用通用 URDF，STOWED 附近的 Joint1/Joint2 被通用限位拒绝。
  核对机身标签确认机械臂为 `D1095` 后，启用仓库已有硬件档案；手动将 Joint1
  从约 `-90.2 deg` 调整到 `-88.0 deg`。
- 最终无运动预检全部通过：网络、关节反馈与限位、彩色/对齐深度 CameraInfo、
  IMU 静止和重力检测均为 PASS，预检期间控制器保持关闭。
- 完整真机栈启动后执行了一次受限 STOWED 恢复，最终反馈约为
  `[0.4, -88.1, 89.1, 0.1, 0.9, -0.1] deg`，并出现
  `D1 REAL CONTROL STACK READY` 横幅。
- `/arm/tasks/pick_object`、`/arm/tasks/drop_object` 均在线；任务状态为
  `state=1`、`payload_state=0`、`canonical_pose=0`（READY_STOWED）。
- RViz 首次因容器 root 没有 X11 授权而退出。宿主机执行
  `xhost +SI:localuser:root` 后单独重启 RViz 成功；`nouveau/dri3` 警告为图形加速
  回退，OpenGL 4.5 和模型加载正常。

构建时 GitHub 的 HTTP/2/TLS 连接连续两次在克隆固定版本的 Unitree SDK2 时
提前终止。`deploy/Dockerfile` 因此对该克隆固定使用 HTTP/1.1，并加入最多三次
重试；SDK2 提交仍固定为上游指定的
`65e19c625b76b697f94e0b953e296ecc0ce7b4a1`，没有改变依赖版本。

## EAI 目录整理

2026-09-07 将重复仓库、旧工作区和备份统一移动到以下可恢复目录，暂未永久
删除：

`/home/liuzeqi/EAI/_pending_cleanup_20260907`

当前主项目保持在 `/home/liuzeqi/EAI/main/Go2_Codebase`，三维场景建图内容保持
在 `/home/liuzeqi/EAI/go2`。旧机械臂未提交文件另有一份 46 KiB 精简备份：

`/home/liuzeqi/EAI/main/Go2_Codebase/local_backups/unitree_arm_git_uncommitted_20260907.tar.gz`

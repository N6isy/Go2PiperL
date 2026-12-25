#!/usr/bin/env python3
"""ATEC Go2 MLP real-robot launcher.

只需先修改下面“用户需要填写/确认的配置”，然后运行：
    python3.10 run_go2_policy.py
"""

from pathlib import Path
import sys

# setup.sh installs binary/runtime dependencies here so the project does not
# depend on a global Python environment or a system venv module.
PROJECT_ROOT = Path(__file__).resolve().parent
LOCAL_DEPENDENCIES = PROJECT_ROOT / ".python_deps"
if LOCAL_DEPENDENCIES.is_dir():
    sys.path.insert(0, str(LOCAL_DEPENDENCIES))

from sim2real.runner import RunConfig, run  # noqa: E402


# ============================================================================
# 用户需要填写/确认的配置
# ============================================================================

# "harness_control" 是 WiFi 吊架冒烟测试专用：允许部署一致性 FAIL，但仍要求
# 功能安全 PASS、无摔倒/越界/异常，并强制低速短时自动命令。它不能用于落地测试。
# 正式 "control" 仍只接受有线和完整 MuJoCo PASS。
RUN_MODE = "harness_control"  # offline | preflight | harness_control | control

# Linux 网卡名，不是机器人 IP。用 `ip -br link` 查看，例如 "enp3s0"。
NETWORK_INTERFACE = "wlo1"

# 仅用于启动时辅助 ping；DDS 实际使用上面的网卡名。可留空。
ROBOT_IP = "192.168.123.20"
DOMAIN_ID = 0

# control 模式使用官方 StandDown + ReleaseMode 释放 normal/sport_mode，然后要求
# 第二次口令并执行三阶段 FixStand。保持 True 才能从 normal 安全进入低层状态机；
# RPC 释放失败时脚本仍会拒绝发布 lowcmd。
AUTO_RELEASE_SPORT_MODE = True

# 实机控制必须有可靠吊架/支撑保护。保持 True 会要求三次精确口令。
REQUIRE_SUPPORTED_ROBOT = True

# 训练仿真 PD 是 25 / 0.5。首测不要提高 KP，也不要降低安全限制。
KP = 25.0
KD = 0.5
DAMPING_KD = 3.0

# ============================================================================
# 安全参数（首轮测试建议保持默认）
# ============================================================================

STAND_RAMP_SECONDS = 4.0
# StandDown 后三段起身动作中，每一段的持续时间。
FIX_STAND_STAGE_SECONDS = 3.0
# 起身插值结束后，必须连续满足位置/速度容差才允许进入策略。
STAND_CONVERGENCE_TIMEOUT_SECONDS = 8.0
# 吊架承重时后腿会出现约 0.40rad 稳态误差；实验模式最多允许 0.45rad，
# 同时仍要求实体关节位于 SAFE_Q 范围内。正式 control 会强制不超过 0.25rad。
STAND_CONVERGENCE_Q_TOLERANCE_RAD = 0.45
STAND_CONVERGENCE_DQ_TOLERANCE_RAD_S = 0.50
# MuJoCo 对比中 0.5 秒比 3 秒更快恢复承重，且仍保持无冲击接管。
POLICY_BLEND_SECONDS = 0.5
POLICY_HANDOVER_KD = 1.0
POLICY_SHADOW_SECONDS = 0.5
STATE_TIMEOUT_SECONDS = 0.10
# ReleaseMode 前先验证 LowState 连续性；正式控制模式拒绝无线网卡。
# WiFi 吊架实验先观察 15 秒，允许的最大空档仍必须小于 100ms watchdog。
# 正式 control 会强制要求 MAX_LOWSTATE_GAP_SECONDS <= 0.05。
LINK_QUALIFICATION_SECONDS = 15.0
MAX_LOWSTATE_GAP_SECONDS = 0.08
MAX_TILT_DEGREES = 30.0
MAX_MOTOR_TEMPERATURE_C = 65.0
ACTION_COMMAND_LIMIT = 3.8
ACTION_ABORT_LIMIT = 6.0
# 当前 policy.pt 在完整 MuJoCo 流程中的最小无稳态介入值略高于 0.70rad/tick；
# 0.75 通过站立/前进/转向/停止验证，异常 action 仍受 3.8/6.0 两级保护。
MAX_Q_STEP_PER_POLICY_TICK = 0.75
# 速度命令约在 0.15--0.25 秒内平滑接入/归零，避免命令阶跃诱发单周期关节越界。
COMMAND_LINEAR_SLEW_RATE = 2.0
COMMAND_YAW_SLEW_RATE = 2.0
# control 模式必须读取最近一次完整 MuJoCo 门禁报告；报告 FAIL/缺失/过期时拒绝实机。
SIM2SIM_GATE_REPORT = PROJECT_ROOT / "logs" / "sim2sim_gate_latest.json"

# 首测速度被有意限制为训练范围的一半左右。
COMMAND_VX_LIMIT = 0.50
COMMAND_VY_LIMIT = 0.30
COMMAND_WZ_LIMIT = 0.50
COMMAND_LINEAR_STEP = 0.05
COMMAND_YAW_STEP = 0.05

# "forward_yaw" 自动执行：静止 → 前进 → 左转 → 停止保持。
# 空格可提前进入停止保持，x/ESC/Ctrl-C 仍进入阻尼急停。
COMMAND_MODE = "forward_yaw"  # "keyboard" | "forward_yaw"
SCRIPTED_STAND_SECONDS = 3.0
SCRIPTED_FORWARD_SECONDS = 5.0
SCRIPTED_YAW_SECONDS = 5.0
SCRIPTED_STOP_SECONDS = 3.0
SCRIPTED_FORWARD_VX = 0.50
SCRIPTED_YAW_WZ = 0.30


def build_config() -> RunConfig:
    """Build the shared deployment configuration without starting any DDS I/O."""
    root = PROJECT_ROOT
    return RunConfig(
        project_root=root,
        run_mode=RUN_MODE,
        network_interface=NETWORK_INTERFACE,
        robot_ip=ROBOT_IP,
        domain_id=DOMAIN_ID,
        auto_release_sport_mode=AUTO_RELEASE_SPORT_MODE,
        require_supported_robot=REQUIRE_SUPPORTED_ROBOT,
        kp=KP,
        kd=KD,
        damping_kd=DAMPING_KD,
        stand_ramp_seconds=STAND_RAMP_SECONDS,
        fix_stand_stage_seconds=FIX_STAND_STAGE_SECONDS,
        stand_convergence_timeout_seconds=STAND_CONVERGENCE_TIMEOUT_SECONDS,
        stand_convergence_q_tolerance_rad=STAND_CONVERGENCE_Q_TOLERANCE_RAD,
        stand_convergence_dq_tolerance_rad_s=STAND_CONVERGENCE_DQ_TOLERANCE_RAD_S,
        policy_blend_seconds=POLICY_BLEND_SECONDS,
        policy_handover_kd=POLICY_HANDOVER_KD,
        policy_shadow_seconds=POLICY_SHADOW_SECONDS,
        state_timeout_seconds=STATE_TIMEOUT_SECONDS,
        link_qualification_seconds=LINK_QUALIFICATION_SECONDS,
        max_lowstate_gap_seconds=MAX_LOWSTATE_GAP_SECONDS,
        max_tilt_degrees=MAX_TILT_DEGREES,
        max_motor_temperature_c=MAX_MOTOR_TEMPERATURE_C,
        action_command_limit=ACTION_COMMAND_LIMIT,
        action_abort_limit=ACTION_ABORT_LIMIT,
        max_q_step_per_policy_tick=MAX_Q_STEP_PER_POLICY_TICK,
        command_linear_slew_rate=COMMAND_LINEAR_SLEW_RATE,
        command_yaw_slew_rate=COMMAND_YAW_SLEW_RATE,
        sim2sim_gate_report=SIM2SIM_GATE_REPORT,
        command_vx_limit=COMMAND_VX_LIMIT,
        command_vy_limit=COMMAND_VY_LIMIT,
        command_wz_limit=COMMAND_WZ_LIMIT,
        command_linear_step=COMMAND_LINEAR_STEP,
        command_yaw_step=COMMAND_YAW_STEP,
        command_mode=COMMAND_MODE,
        scripted_stand_seconds=SCRIPTED_STAND_SECONDS,
        scripted_forward_seconds=SCRIPTED_FORWARD_SECONDS,
        scripted_yaw_seconds=SCRIPTED_YAW_SECONDS,
        scripted_stop_seconds=SCRIPTED_STOP_SECONDS,
        scripted_forward_vx=SCRIPTED_FORWARD_VX,
        scripted_yaw_wz=SCRIPTED_YAW_WZ,
    )


if __name__ == "__main__":
    config = build_config()
    try:
        run(config)
    except KeyboardInterrupt:
        print("\n收到 Ctrl-C。")
    except Exception as exc:
        raise SystemExit(f"\n启动/运行终止：{exc}") from exc

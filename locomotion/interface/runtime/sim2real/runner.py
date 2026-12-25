"""Preflight and safety-state-machine orchestration."""

from __future__ import annotations

import csv
import hashlib
import json
import math
import select
import socket
import subprocess
import sys
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from .contract import (
    DEFAULT_Q,
    JOINT_NAMES,
    POLICY_CONTRACT,
    POLICY_TO_SDK,
    SAFE_Q_MAX,
    SAFE_Q_MIN,
    joint_target_to_equivalent_action,
    policy_to_sdk,
    raw_action_to_joint_target,
    sdk_to_policy,
)
from .keyboard import Keyboard
from .policy import NumpyPolicy, build_observation, projected_gravity_from_wxyz
from .sdk_bridge import Go2SDKBridge, RobotState


# Official Go2 low-level example waypoints, followed by this policy's exact
# training default. They provide a deliberate prone/crouch -> stand transition
# after SportClient.StandDown() instead of attempting one large direct move.
FIX_STAND_CROUCH_Q = np.asarray(
    [
        0.0, 1.36, -2.65,
        0.0, 1.36, -2.65,
        -0.2, 1.36, -2.65,
        0.2, 1.36, -2.65,
    ],
    dtype=np.float32,
)
FIX_STAND_NEUTRAL_Q = np.asarray([0.0, 0.67, -1.3] * 4, dtype=np.float32)

# Broad plausibility envelope used only to decide whether a supported robot may
# enter FixStand. Policy targets still use the narrower SAFE_Q_MIN/MAX limits.
FIX_STAND_START_Q_MIN = np.asarray([-1.0, -1.2, -2.9] * 4, dtype=np.float32)
FIX_STAND_START_Q_MAX = np.asarray([1.0, 3.0, -0.4] * 4, dtype=np.float32)
SIM2SIM_GATE_INPUT_FILES = (
    "go2_policy_api.py",
    "run_go2_control_cli.py",
    "run_go2_policy.py",
    "run_sim2sim_gate.py",
    "sim2real/contract.py",
    "sim2real/controller.py",
    "sim2real/policy.py",
    "sim2real/runner.py",
    "sim2real/sdk_bridge.py",
    "sim2real/mujoco_runner.py",
)
RUN_MODES = {"offline", "preflight", "control", "harness_control"}
HARNESS_MAX_LOWSTATE_GAP_S = 0.08
CONTROL_MAX_LOWSTATE_GAP_S = 0.05
HARNESS_MAX_FORWARD_VX = 0.50
HARNESS_MAX_YAW_WZ = 0.30
HARNESS_MAX_FORWARD_PHASE_S = 5.0
HARNESS_MAX_YAW_PHASE_S = 5.0
HARNESS_MIN_STAND_PHASE_S = 3.0
HARNESS_MIN_STOP_PHASE_S = 3.0
CONTROL_MAX_STAND_Q_ERROR_RAD = 0.25
HARNESS_MAX_STAND_Q_ERROR_RAD = 0.45


@dataclass(frozen=True)
class RunConfig:
    project_root: Path
    run_mode: str
    network_interface: str
    robot_ip: str
    domain_id: int
    auto_release_sport_mode: bool
    require_supported_robot: bool
    kp: float
    kd: float
    damping_kd: float
    stand_ramp_seconds: float
    fix_stand_stage_seconds: float
    stand_convergence_timeout_seconds: float
    stand_convergence_q_tolerance_rad: float
    stand_convergence_dq_tolerance_rad_s: float
    policy_blend_seconds: float
    policy_handover_kd: float
    policy_shadow_seconds: float
    state_timeout_seconds: float
    link_qualification_seconds: float
    max_lowstate_gap_seconds: float
    max_tilt_degrees: float
    max_motor_temperature_c: float
    action_command_limit: float
    action_abort_limit: float
    max_q_step_per_policy_tick: float
    command_linear_slew_rate: float
    command_yaw_slew_rate: float
    sim2sim_gate_report: Path
    command_vx_limit: float
    command_vy_limit: float
    command_wz_limit: float
    command_linear_step: float
    command_yaw_step: float
    command_mode: str
    scripted_stand_seconds: float
    scripted_forward_seconds: float
    scripted_yaw_seconds: float
    scripted_stop_seconds: float
    scripted_forward_vx: float
    scripted_yaw_wz: float


def _validate_config(config: RunConfig) -> None:
    if config.run_mode not in RUN_MODES:
        raise ValueError(
            "RUN_MODE 必须为 'offline'、'preflight'、'control' "
            "或 'harness_control'"
        )
    if not config.network_interface and config.run_mode != "offline":
        raise ValueError("请在入口脚本顶部填写 NETWORK_INTERFACE")
    if config.run_mode != "offline":
        names = {name for _, name in socket.if_nameindex()}
        if config.network_interface not in names:
            raise ValueError(
                f"网卡 {config.network_interface!r} 不存在。"
                f"可用网卡: {', '.join(sorted(names))}"
            )
        if (
            config.run_mode == "control"
            and (Path("/sys/class/net") / config.network_interface / "wireless").exists()
        ):
            raise RuntimeError(
                f"网卡 {config.network_interface!r} 是无线网卡；"
                "500 Hz LowCmd 实机控制只允许有线直连"
            )
    if config.run_mode == "control" and (
        config.max_lowstate_gap_seconds > CONTROL_MAX_LOWSTATE_GAP_S
    ):
        raise ValueError("正式 control 的 MAX_LOWSTATE_GAP_SECONDS 不得超过 0.05")
    if config.run_mode == "control" and (
        config.stand_convergence_q_tolerance_rad
        > CONTROL_MAX_STAND_Q_ERROR_RAD
    ):
        raise ValueError("正式 control 的站姿收敛误差不得超过 0.25rad")
    if config.run_mode == "harness_control":
        if not config.require_supported_robot:
            raise ValueError("harness_control 必须保持 REQUIRE_SUPPORTED_ROBOT=True")
        if config.command_mode not in {"forward_yaw", "external"}:
            raise ValueError("harness_control 只允许 forward_yaw 或 external 命令")
        if config.max_lowstate_gap_seconds > HARNESS_MAX_LOWSTATE_GAP_S:
            raise ValueError("harness_control 的 MAX_LOWSTATE_GAP_SECONDS 不得超过 0.08")
        if config.command_mode == "forward_yaw":
            if config.scripted_stand_seconds < HARNESS_MIN_STAND_PHASE_S:
                raise ValueError("harness_control 启动零速站立不得短于 3 秒")
            if config.scripted_forward_seconds > HARNESS_MAX_FORWARD_PHASE_S:
                raise ValueError("harness_control 前进不得超过 5 秒")
            if config.scripted_yaw_seconds > HARNESS_MAX_YAW_PHASE_S:
                raise ValueError("harness_control 转向不得超过 5 秒")
            if config.scripted_stop_seconds < HARNESS_MIN_STOP_PHASE_S:
                raise ValueError("harness_control 停止观察不得短于 3 秒")
            if config.scripted_forward_vx > HARNESS_MAX_FORWARD_VX:
                raise ValueError("harness_control 前进速度不得超过 0.50 m/s")
            if config.scripted_yaw_wz > HARNESS_MAX_YAW_WZ:
                raise ValueError("harness_control 转向速度不得超过 0.30 rad/s")
        elif (
            config.command_vx_limit > HARNESS_MAX_FORWARD_VX
            or config.command_wz_limit > HARNESS_MAX_YAW_WZ
        ):
            raise ValueError(
                "harness_control external 接口速度上限不得超过 "
                "vx=0.50m/s、|wz|=0.30rad/s"
            )
        if (
            config.stand_convergence_q_tolerance_rad
            > HARNESS_MAX_STAND_Q_ERROR_RAD
        ):
            raise ValueError("harness_control 的站姿收敛误差不得超过 0.45rad")
    if not 0.0 < config.kp <= 40.0:
        raise ValueError("初次部署要求 0 < KP <= 40")
    if not 0.0 < config.kd <= 5.0:
        raise ValueError("初次部署要求 0 < KD <= 5")
    if not 0.0 < config.damping_kd <= 5.0:
        raise ValueError("初次部署要求 0 < DAMPING_KD <= 5")
    if not 1.0 <= config.fix_stand_stage_seconds <= 10.0:
        raise ValueError("FIX_STAND_STAGE_SECONDS 必须在 1 到 10 秒之间")
    if not 1.0 <= config.stand_convergence_timeout_seconds <= 30.0:
        raise ValueError("STAND_CONVERGENCE_TIMEOUT_SECONDS 必须在 1 到 30 秒之间")
    if not 0.05 <= config.stand_convergence_q_tolerance_rad <= 0.5:
        raise ValueError("STAND_CONVERGENCE_Q_TOLERANCE_RAD 必须在 0.05 到 0.5 之间")
    if not 0.05 <= config.stand_convergence_dq_tolerance_rad_s <= 2.0:
        raise ValueError(
            "STAND_CONVERGENCE_DQ_TOLERANCE_RAD_S 必须在 0.05 到 2.0 之间"
        )
    if not 0.02 <= config.state_timeout_seconds <= 0.5:
        raise ValueError("STATE_TIMEOUT_SECONDS 必须在 0.02 到 0.5 秒之间")
    if not config.kd <= config.policy_handover_kd <= 5.0:
        raise ValueError("POLICY_HANDOVER_KD 必须不小于 KD 且不大于 5")
    if not 0.2 <= config.policy_shadow_seconds <= 3.0:
        raise ValueError("POLICY_SHADOW_SECONDS 必须在 0.2 到 3 秒之间")
    if not 3.0 <= config.link_qualification_seconds <= 30.0:
        raise ValueError("LINK_QUALIFICATION_SECONDS 必须在 3 到 30 秒之间")
    if not 0.01 <= config.max_lowstate_gap_seconds < config.state_timeout_seconds:
        raise ValueError("MAX_LOWSTATE_GAP_SECONDS 必须小于 STATE_TIMEOUT_SECONDS")
    if config.command_mode not in {"keyboard", "forward_yaw", "external"}:
        raise ValueError("COMMAND_MODE 必须是 'keyboard'、'forward_yaw' 或 'external'")
    durations = (
        config.scripted_stand_seconds,
        config.scripted_forward_seconds,
        config.scripted_yaw_seconds,
        config.scripted_stop_seconds,
    )
    if any(duration <= 0.0 for duration in durations):
        raise ValueError("自动命令各阶段时间必须大于 0")
    if not 0.0 <= config.scripted_forward_vx <= config.command_vx_limit:
        raise ValueError("SCRIPTED_FORWARD_VX 超出前进命令限制")
    if not 0.0 <= config.scripted_yaw_wz <= config.command_wz_limit:
        raise ValueError("SCRIPTED_YAW_WZ 超出转向命令限制")
    if not 0.0 < config.action_command_limit < config.action_abort_limit:
        raise ValueError("ACTION_COMMAND_LIMIT 必须小于 ACTION_ABORT_LIMIT")
    if not 0.01 <= config.max_q_step_per_policy_tick <= 1.0:
        raise ValueError("MAX_Q_STEP_PER_POLICY_TICK 必须在 0.01 到 1.0rad 之间")
    if config.command_linear_slew_rate <= 0.0 or config.command_yaw_slew_rate <= 0.0:
        raise ValueError("命令变化率必须大于 0")
    if tuple(POLICY_TO_SDK.tolist()) != tuple(range(12)):
        raise RuntimeError("当前 checkpoint 与 Go2 SDK 的关节映射不是预期的 identity")


def _qualify_lowstate_link(bridge: Go2SDKBridge, config: RunConfig) -> None:
    """Measure LowState continuity before releasing the high-level controller."""
    bridge.reset_link_stats()
    deadline = time.monotonic() + config.link_qualification_seconds
    lost_baseline = None
    lost_latest = None
    lost_changed = False
    while time.monotonic() < deadline:
        state = bridge.get_state()
        if state is None:
            time.sleep(0.01)
            continue
        _validate_state(state, config)
        if lost_baseline is None:
            lost_baseline = state.lost.copy()
        lost_latest = state.lost.copy()
        if not np.array_equal(lost_latest, lost_baseline):
            lost_changed = True
        time.sleep(0.01)
    stats = bridge.get_link_stats()
    minimum_samples = int(config.link_qualification_seconds * 50.0)
    if (
        stats.valid_samples < minimum_samples
        or stats.max_valid_gap_s > config.max_lowstate_gap_seconds
        or stats.latest_age_s > config.max_lowstate_gap_seconds
        or stats.crc_errors
        or stats.malformed_samples
        or lost_changed
    ):
        raise RuntimeError(
            "LowState 链路质量不合格，禁止 ReleaseMode："
            f"samples={stats.valid_samples}，"
            f"max_gap={stats.max_valid_gap_s * 1000.0:.1f}ms，"
            f"latest_age={stats.latest_age_s * 1000.0:.1f}ms，"
            f"crc_errors={stats.crc_errors}，"
            f"malformed={stats.malformed_samples}，"
            f"motor_lost_baseline="
            f"{None if lost_baseline is None else lost_baseline.tolist()}，"
            f"motor_lost_latest="
            f"{None if lost_latest is None else lost_latest.tolist()}"
        )
    print(
        "LowState 链路质量通过："
        f"{stats.valid_samples} samples/{config.link_qualification_seconds:.1f}s，"
        f"max_gap={stats.max_valid_gap_s * 1000.0:.1f}ms"
    )


def _validate_gate_safety_scenarios(gate: dict) -> None:
    required_capabilities = {"stand", "forward", "yaw", "stop"}
    capabilities = gate.get("capability_scope")
    if not isinstance(capabilities, list) or not required_capabilities.issubset(
        set(capabilities)
    ):
        raise RuntimeError("MuJoCo 门禁未完整覆盖站立、前进、转向和停止")
    scenarios = gate.get("scenario_results")
    if not isinstance(scenarios, list) or not scenarios:
        raise RuntimeError("MuJoCo 门禁缺少逐场景结果")
    required_metric_keys = {
        "fall_time_s",
        "nonfinite_detected",
        "action_abort_detected",
        "joint_limit_violation_steps",
    }
    for index, scenario in enumerate(scenarios):
        if not isinstance(scenario, dict):
            raise RuntimeError(f"MuJoCo 门禁场景 {index} 格式错误")
        failures = scenario.get("failures")
        metrics = scenario.get("metrics")
        if not isinstance(failures, list) or not isinstance(metrics, dict):
            raise RuntimeError(f"MuJoCo 门禁场景 {index} 缺少安全明细")
        if not required_metric_keys.issubset(metrics):
            raise RuntimeError(f"MuJoCo 门禁场景 {index} 缺少必要安全指标")
        if failures:
            raise RuntimeError(
                f"MuJoCo 门禁场景 {index} 存在安全失败，拒绝吊架实验: {failures}"
            )
        if metrics.get("fall_time_s") is not None:
            raise RuntimeError(f"MuJoCo 门禁场景 {index} 检测到倾倒")
        if bool(metrics.get("nonfinite_detected")):
            raise RuntimeError(f"MuJoCo 门禁场景 {index} 检测到非有限数值")
        if bool(metrics.get("action_abort_detected")):
            raise RuntimeError(f"MuJoCo 门禁场景 {index} 触发 action abort")
        if metrics.get("joint_limit_violation_steps") != 0:
            raise RuntimeError(f"MuJoCo 门禁场景 {index} 存在机械关节越界")
    deployment_profiles = {
        scenario.get("profile")
        for scenario in scenarios
        if scenario.get("pipeline") == "deployment"
    }
    if not {"stand", "forward", "yaw"}.issubset(deployment_profiles):
        raise RuntimeError("MuJoCo 门禁缺少部署侧站立、前进或转向场景")


def _validate_sim2sim_gate(
    config: RunConfig, *, allow_fidelity_failure: bool = False
) -> None:
    path = config.sim2sim_gate_report
    if not path.is_file():
        raise RuntimeError(
            f"缺少 MuJoCo 门禁报告: {path}\n"
            "先运行 python3.10 run_sim2sim_gate.py；全部场景 PASS 后才能进入 control"
        )
    try:
        gate = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise RuntimeError(f"MuJoCo 门禁报告不可读: {path}") from exc
    _validate_gate_safety_scenarios(gate)
    scenarios = gate["scenario_results"]
    if allow_fidelity_failure:
        if gate.get("functional_result") != "PASS":
            raise RuntimeError(
                f"MuJoCo 功能安全门禁为 {gate.get('functional_result')!r}，"
                f"拒绝吊架实验: {path}"
            )
    elif (
        gate.get("result") != "PASS"
        or gate.get("functional_result") != "PASS"
        or gate.get("deployment_fidelity_result") != "PASS"
        or any(scenario.get("result") != "PASS" for scenario in scenarios)
    ):
        raise RuntimeError(
            "MuJoCo 完整门禁或逐场景结果未全部 PASS，拒绝正式实机控制: "
            f"{path}"
        )
    if gate.get("policy_model_sha256") != POLICY_CONTRACT.model_sha256:
        raise RuntimeError("MuJoCo 门禁报告对应的策略模型与当前模型不一致")
    generated = gate.get("generated_unix_s")
    if not isinstance(generated, (int, float)) or time.time() - generated > 7 * 86400:
        raise RuntimeError("MuJoCo 门禁报告已超过 7 天，请重新执行完整验证")
    file_hashes = gate.get("deployment_file_sha256")
    if not isinstance(file_hashes, dict):
        raise RuntimeError("MuJoCo 门禁报告缺少部署源文件哈希")
    if set(file_hashes) != set(SIM2SIM_GATE_INPUT_FILES):
        raise RuntimeError("MuJoCo 门禁报告的部署源文件集合不完整")
    for relative in SIM2SIM_GATE_INPUT_FILES:
        expected = file_hashes[relative]
        candidate = config.project_root / relative
        if not candidate.is_file():
            raise RuntimeError(f"门禁所验证的部署文件已缺失: {candidate}")
        actual = hashlib.sha256(candidate.read_bytes()).hexdigest()
        if actual != expected:
            raise RuntimeError(f"门禁完成后部署文件发生变化，请重新验证: {relative}")


def _ping(ip: str) -> str:
    if not ip:
        return "未配置 ROBOT_IP（不影响 DDS；仅跳过辅助 ping）"
    result = subprocess.run(
        ["ping", "-c", "1", "-W", "1", ip],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        check=False,
    )
    return "ping 成功" if result.returncode == 0 else "ping 失败（DDS 仍将独立检查）"


def _validate_state(state: RobotState, config: RunConfig) -> None:
    if state.lost.shape != (12,):
        raise RuntimeError(f"MotorState.lost 数组形状错误: {state.lost.shape}")
    if np.max(state.temperature) >= config.max_motor_temperature_c:
        raise RuntimeError(
            f"电机温度过高: max={float(np.max(state.temperature)):.1f}°C"
        )
    if not 10.0 <= state.power_v <= 40.0:
        raise RuntimeError(f"电源电压读数异常: {state.power_v:.2f} V")
    if np.max(np.abs(state.dq_sdk)) > 35.0:
        raise RuntimeError("关节速度读数异常")
    if np.max(np.abs(state.q_sdk)) > 4.0:
        raise RuntimeError("关节角读数超出可信范围")
    gravity = projected_gravity_from_wxyz(state.quaternion_wxyz)
    tilt = math.degrees(math.acos(float(np.clip(-gravity[2], -1.0, 1.0))))
    if tilt > config.max_tilt_degrees:
        raise RuntimeError(
            f"机身倾角 {tilt:.1f}° 超过限制 {config.max_tilt_degrees:.1f}°"
        )


def _print_state(state: RobotState) -> None:
    gravity = projected_gravity_from_wxyz(state.quaternion_wxyz)
    tilt = math.degrees(math.acos(float(np.clip(-gravity[2], -1.0, 1.0))))
    print(f"LowState 正常: 电压={state.power_v:.2f}V, 最大温度={np.max(state.temperature):.0f}°C")
    print(f"IMU wxyz={state.quaternion_wxyz.round(4).tolist()}, 倾角={tilt:.1f}°")
    if np.any(state.lost != 0):
        affected = [
            f"{JOINT_NAMES[index]}={int(state.lost[index])}"
            for index in np.flatnonzero(state.lost)
        ]
        print(
            "注意：MotorState.lost 存在非零启动基线："
            + ", ".join(affected)
            + "；只有计数保持不变才允许继续"
        )
    for i, name in enumerate(JOINT_NAMES):
        print(
            f"  SDK[{i:2d}] {name:15s} q={state.q_sdk[i]:+7.3f} "
            f"dq={state.dq_sdk[i]:+7.3f}"
        )


def _ramp_position(
    bridge: Go2SDKBridge,
    start_q_sdk: np.ndarray,
    end_q_sdk: np.ndarray,
    duration: float,
    kp: float,
    kd: float,
    config: RunConfig,
) -> None:
    start = time.monotonic()
    while True:
        elapsed = time.monotonic() - start
        alpha = min(1.0, elapsed / duration)
        # Cubic smoothstep has zero endpoint velocity.
        blend = alpha * alpha * (3.0 - 2.0 * alpha)
        q = (1.0 - blend) * start_q_sdk + blend * end_q_sdk
        bridge.set_position(q, kp=kp, kd=kd)
        state = bridge.get_state()
        if state is None:
            raise RuntimeError("站姿插值期间 LowState 消失")
        _validate_state(state, config)
        if bridge.watchdog_tripped.is_set():
            detail = f": {bridge.publisher_fault}" if bridge.publisher_fault else ""
            raise RuntimeError(f"站姿插值期间触发通信/遥控急停{detail}")
        if alpha >= 1.0:
            return
        time.sleep(0.01)


def _validate_fix_stand_start(state: RobotState) -> None:
    q_policy = sdk_to_policy(state.q_sdk)
    if np.any(q_policy < FIX_STAND_START_Q_MIN) or np.any(q_policy > FIX_STAND_START_Q_MAX):
        raise RuntimeError(
            "当前关节角超出 FixStand 可接受起始范围，拒绝自动起身。"
            f"\n当前 q={q_policy.round(3).tolist()}"
        )
    max_speed = float(np.max(np.abs(state.dq_sdk)))
    if max_speed > 1.0:
        raise RuntimeError(
            f"机器人仍在明显运动 (|dq|max={max_speed:.3f} rad/s)，拒绝启动 FixStand"
        )


def _wait_for_stationary_state(
    bridge: Go2SDKBridge,
    config: RunConfig,
    timeout_s: float = 6.0,
    max_dq: float = 0.3,
) -> RobotState:
    """Wait until StandDown has stopped moving before offering FixStand."""
    deadline = time.monotonic() + timeout_s
    consecutive = 0
    latest = None
    while time.monotonic() < deadline:
        state = bridge.get_state()
        if state is None or time.monotonic() - state.received_at > config.state_timeout_seconds:
            consecutive = 0
            time.sleep(0.02)
            continue
        _validate_state(state, config)
        latest = state
        if float(np.max(np.abs(state.dq_sdk))) <= max_dq:
            consecutive += 1
            if consecutive >= 10:
                return state
        else:
            consecutive = 0
        time.sleep(0.02)
    speed = math.inf if latest is None else float(np.max(np.abs(latest.dq_sdk)))
    raise RuntimeError(
        f"StandDown 后 {timeout_s:.1f} 秒内未稳定 "
        f"(|dq|max={speed:.3f} rad/s)，拒绝启动 FixStand"
    )


def _run_fix_stand(
    bridge: Go2SDKBridge,
    start_q_sdk: np.ndarray,
    config: RunConfig,
) -> None:
    stage_seconds = config.fix_stand_stage_seconds
    transition_kd = max(config.kd, 1.0)
    stages = (
        ("深蹲收腿姿态", policy_to_sdk(FIX_STAND_CROUCH_Q)),
        ("中性固定站姿", policy_to_sdk(FIX_STAND_NEUTRAL_Q)),
        ("策略训练默认站姿", policy_to_sdk(DEFAULT_Q)),
    )
    current = np.asarray(start_q_sdk, dtype=np.float32)
    for index, (name, target) in enumerate(stages, start=1):
        print(f"FixStand {index}/3：缓慢移动到{name}（{stage_seconds:.1f} 秒）")
        _ramp_position(
            bridge,
            current,
            target,
            stage_seconds,
            config.kp,
            transition_kd,
            config,
        )
        current = target


def _wait_for_stand_convergence(
    bridge: Go2SDKBridge,
    config: RunConfig,
) -> RobotState:
    """Require the physical state to converge before enabling the actor."""
    deadline = time.monotonic() + config.stand_convergence_timeout_seconds
    consecutive = 0
    latest_q_error = math.inf
    latest_dq = math.inf
    latest_q_policy = None
    latest_q_error_vector = None
    latest = None
    while time.monotonic() < deadline:
        state = bridge.get_state()
        if state is None or time.monotonic() - state.received_at > config.state_timeout_seconds:
            consecutive = 0
            time.sleep(0.02)
            continue
        _validate_state(state, config)
        if bridge.watchdog_tripped.is_set():
            detail = f": {bridge.publisher_fault}" if bridge.publisher_fault else ""
            raise RuntimeError(f"等待站姿收敛期间触发通信/遥控急停{detail}")
        latest = state
        latest_q_policy = sdk_to_policy(state.q_sdk)
        latest_q_error_vector = latest_q_policy - DEFAULT_Q
        if np.any(latest_q_policy < SAFE_Q_MIN) or np.any(latest_q_policy > SAFE_Q_MAX):
            raise RuntimeError(
                "等待站姿收敛时实体关节超出策略安全范围，拒绝启动策略："
                f"q={latest_q_policy.round(3).tolist()}"
            )
        latest_q_error = float(np.max(np.abs(latest_q_error_vector)))
        latest_dq = float(np.max(np.abs(state.dq_sdk)))
        if (
            latest_q_error <= config.stand_convergence_q_tolerance_rad
            and latest_dq <= config.stand_convergence_dq_tolerance_rad_s
        ):
            consecutive += 1
            if consecutive >= 10:
                limiting_index = int(np.argmax(np.abs(latest_q_error_vector)))
                print(
                    "站姿稳定检查通过："
                    f"|q-q_default|max={latest_q_error:.3f}rad "
                    f"({JOINT_NAMES[limiting_index]})，"
                    f"|dq|max={latest_dq:.3f}rad/s"
                )
                return state
        else:
            consecutive = 0
        time.sleep(0.02)
    if latest is None:
        raise RuntimeError("站姿收敛检查期间没有收到有效 LowState")
    limiting_index = int(np.argmax(np.abs(latest_q_error_vector)))
    raise RuntimeError(
        "站姿未收敛，拒绝启动策略："
        f"|q-q_default|max={latest_q_error:.3f}rad，"
        f"最大误差关节={JOINT_NAMES[limiting_index]}，"
        f"q={latest_q_policy[limiting_index]:+.3f}rad，"
        f"default={DEFAULT_Q[limiting_index]:+.3f}rad，"
        f"|dq|max={latest_dq:.3f}rad/s；"
        f"各关节误差={latest_q_error_vector.round(3).tolist()}"
    )


def _input_while_safe(
    bridge: Go2SDKBridge,
    prompt: str,
    timeout_s: float,
    config: RunConfig,
) -> str:
    """Wait for one terminal line without leaving an energized robot unmonitored."""
    print(prompt, end="", flush=True)
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        state = bridge.get_state()
        if state is None or time.monotonic() - state.received_at > config.state_timeout_seconds:
            raise RuntimeError("等待确认期间 LowState 超时")
        _validate_state(state, config)
        if bridge.watchdog_tripped.is_set():
            detail = f": {bridge.publisher_fault}" if bridge.publisher_fault else ""
            raise RuntimeError(f"等待确认期间触发通信/遥控急停{detail}")
        if select.select([sys.stdin], [], [], 0.1)[0]:
            return sys.stdin.readline().rstrip("\r\n")
    raise TimeoutError(f"{timeout_s:.0f} 秒内未确认，自动进入阻尼停止")


def _command_key(command: np.ndarray, key: str, config: RunConfig) -> tuple[np.ndarray, bool]:
    stop = False
    if key == "w":
        command[0] += config.command_linear_step
    elif key == "s":
        command[0] -= config.command_linear_step
    elif key == "a":
        command[1] += config.command_linear_step
    elif key == "d":
        command[1] -= config.command_linear_step
    elif key == "q":
        command[2] += config.command_yaw_step
    elif key == "e":
        command[2] -= config.command_yaw_step
    elif key == " ":
        command.fill(0.0)
    elif key in {"x", "\x1b", "\x03"}:
        command.fill(0.0)
        stop = True
    command[:] = np.clip(
        command,
        [-config.command_vx_limit, -config.command_vy_limit, -config.command_wz_limit],
        [config.command_vx_limit, config.command_vy_limit, config.command_wz_limit],
    )
    return command, stop


def _scripted_command(elapsed: float, config: RunConfig) -> tuple[np.ndarray, str]:
    stand_end = config.scripted_stand_seconds
    forward_end = stand_end + config.scripted_forward_seconds
    yaw_end = forward_end + config.scripted_yaw_seconds
    stop_end = yaw_end + config.scripted_stop_seconds
    if elapsed < stand_end:
        return np.zeros(3, dtype=np.float32), "静止"
    if elapsed < forward_end:
        return (
            np.asarray([config.scripted_forward_vx, 0.0, 0.0], dtype=np.float32),
            "前进",
        )
    if elapsed < yaw_end:
        return (
            np.asarray([0.0, 0.0, config.scripted_yaw_wz], dtype=np.float32),
            "左转",
        )
    if elapsed < stop_end:
        return np.zeros(3, dtype=np.float32), "停止"
    return np.zeros(3, dtype=np.float32), "停止保持"


def _policy_shadow_precheck(
    bridge: Go2SDKBridge,
    policy: NumpyPolicy,
    config: RunConfig,
) -> None:
    """Infer without applying actor targets while retaining position stiffness."""
    deadline = time.monotonic() + config.policy_shadow_seconds
    next_tick = time.monotonic()
    max_raw = 0.0
    samples = 0
    zero_command = np.zeros(3, dtype=np.float32)
    zero_action = np.zeros(12, dtype=np.float32)
    while time.monotonic() < deadline:
        state = bridge.get_state()
        if state is None or time.monotonic() - state.received_at > config.state_timeout_seconds:
            raise RuntimeError("策略影子预检期间 LowState 超时")
        _validate_state(state, config)
        if bridge.watchdog_tripped.is_set():
            reason = bridge.watchdog_reason or bridge.publisher_fault or "未知原因"
            raise RuntimeError(f"策略影子预检期间 watchdog 触发: {reason}")
        q_policy = sdk_to_policy(state.q_sdk)
        dq_policy = sdk_to_policy(state.dq_sdk)
        observation = build_observation(
            state.gyro_body,
            state.quaternion_wxyz,
            zero_command,
            q_policy,
            dq_policy,
            zero_action,
        )
        raw_action = policy.infer(observation)
        raw_max = float(np.max(np.abs(raw_action)))
        max_raw = max(max_raw, raw_max)
        if raw_max > config.action_abort_limit:
            raise RuntimeError(
                f"策略影子预检输出 {raw_max:.3f} 超过终止阈值，拒绝接管"
            )
        # Reassert the final FixStand target and retain extra damping; actor
        # inference is intentionally not sent during this phase.
        bridge.set_position(
            policy_to_sdk(DEFAULT_Q),
            kp=config.kp,
            kd=config.policy_handover_kd,
        )
        samples += 1
        next_tick += 1.0 / POLICY_CONTRACT.policy_hz
        time.sleep(max(0.0, next_tick - time.monotonic()))
    print(
        f"策略影子预检通过：{samples} samples，raw action|max|={max_raw:.3f}；"
        "位置刚度全程保持"
    )


def _write_policy_log_metadata(log_path: Path) -> None:
    metadata_path = log_path.with_suffix(".meta.json")
    metadata_path.write_text(
        json.dumps(
            {
                "schema_version": 1,
                "policy_model_sha256": POLICY_CONTRACT.model_sha256,
                "policy_weights_sha256": POLICY_CONTRACT.numpy_weights_sha256,
                "policy_hz": POLICY_CONTRACT.policy_hz,
            },
            ensure_ascii=False,
            indent=2,
        )
        + "\n",
        encoding="utf-8",
    )


def _run_policy(bridge: Go2SDKBridge, policy: NumpyPolicy, config: RunConfig) -> None:
    command = np.zeros(3, dtype=np.float32)
    previous_applied_action = np.zeros(12, dtype=np.float32)
    target_policy = DEFAULT_Q.copy()
    period = 1.0 / POLICY_CONTRACT.policy_hz
    start = time.monotonic()
    deadline = start
    log_path = config.project_root / "logs" / time.strftime("go2_%Y%m%d_%H%M%S.csv")
    log_path.parent.mkdir(parents=True, exist_ok=True)
    _write_policy_log_metadata(log_path)
    if config.command_mode == "forward_yaw":
        print(
            "\n策略已启动：自动执行静止→前进→左转→停止保持；"
            "空格可提前停止，x/ESC 进入阻尼急停。"
        )
    else:
        print(
            "\n策略已启动：w/s 前后，a/d 左右，q/e 转向，"
            "空格速度归零，x/ESC 进入阻尼急停。"
        )
    print("原装遥控器 LT+B 可从 LowState 链路触发独立阻尼急停。")
    print(f"运行日志: {log_path}")

    with log_path.open("w", newline="", encoding="utf-8") as log_file, Keyboard() as keyboard:
        writer = csv.writer(log_file)
        writer.writerow(
            ["event", "monotonic_s", "vx", "vy", "wz"]
            + [f"obs_{i}" for i in range(45)]
            + [f"raw_action_{i}" for i in range(12)]
            + [f"q_target_{i}" for i in range(12)]
        )
        tick = 0
        scripted_phase = ""
        scripted_force_stop = False
        while True:
            state = bridge.get_state()
            if state is None or time.monotonic() - state.received_at > config.state_timeout_seconds:
                raise RuntimeError("LowState 超时")
            _validate_state(state, config)
            if bridge.watchdog_tripped.is_set():
                reason = bridge.watchdog_reason or bridge.publisher_fault or "未知原因"
                writer.writerow(["watchdog_abort", time.monotonic(), *command])
                log_file.flush()
                raise RuntimeError(f"通信 watchdog 已触发: {reason}")

            stop = False
            keys = [key.lower() for key in keyboard.read()]
            if config.command_mode == "forward_yaw":
                for key in keys:
                    if key in {"x", "\x1b", "\x03"}:
                        stop = True
                    elif key == " ":
                        scripted_force_stop = True
                command, phase = _scripted_command(
                    time.monotonic() - start, config
                )
                if scripted_force_stop:
                    command.fill(0.0)
                    phase = "人工停止保持"
                if phase != scripted_phase:
                    print(f"\n自动命令阶段：{phase}，command={command.tolist()}")
                    scripted_phase = phase
            else:
                for key in keys:
                    command, key_stop = _command_key(command, key, config)
                    stop = stop or key_stop
            if stop:
                print("\n收到停止键，进入阻尼模式。")
                return

            q_policy = sdk_to_policy(state.q_sdk)
            dq_policy = sdk_to_policy(state.dq_sdk)
            observation = build_observation(
                state.gyro_body,
                state.quaternion_wxyz,
                command,
                q_policy,
                dq_policy,
                previous_applied_action,
            )
            raw_action = policy.infer(observation)
            raw_action_max = float(np.max(np.abs(raw_action)))
            if raw_action_max > config.action_abort_limit:
                writer.writerow(
                    [
                        "action_abort",
                        time.monotonic(),
                        *command,
                        *observation,
                        *raw_action,
                        *target_policy,
                    ]
                )
                log_file.flush()
                raise RuntimeError(
                    f"策略输出超过终止阈值: {raw_action_max:.3f}; "
                    f"|gyro_obs|max={float(np.max(np.abs(observation[0:3]))):.3f}, "
                    f"|q_err|max={float(np.max(np.abs(observation[9:21]))):.3f}, "
                    f"|dq_obs|max={float(np.max(np.abs(observation[21:33]))):.3f}, "
                    f"|prev_applied|max="
                    f"{float(np.max(np.abs(observation[33:45]))):.3f}; "
                    f"日志={log_path}"
                )
            safe_action = np.clip(
                raw_action, -config.action_command_limit, config.action_command_limit
            )
            blend = min(1.0, (time.monotonic() - start) / config.policy_blend_seconds)
            desired_policy = raw_action_to_joint_target(safe_action)
            # Attenuate the first actor targets before joint-boundary clipping.
            # This preserves the intended handover while never commanding past
            # the mechanical safety envelope.
            desired_policy = DEFAULT_Q + blend * (desired_policy - DEFAULT_Q)
            desired_policy = np.clip(desired_policy, SAFE_Q_MIN, SAFE_Q_MAX)
            delta = np.clip(
                desired_policy - target_policy,
                -config.max_q_step_per_policy_tick,
                config.max_q_step_per_policy_tick,
            )
            target_policy = target_policy + delta
            handover_kd = config.kd + (1.0 - blend) * (
                config.policy_handover_kd - config.kd
            )
            bridge.set_position(
                policy_to_sdk(target_policy),
                config.kp,
                handover_kd,
            )
            # During handover report the target actually applied; once blend-in
            # is complete restore the checkpoint's training observation
            # semantics (previous raw actor action).
            previous_applied_action = (
                raw_action
                if blend >= 1.0
                else joint_target_to_equivalent_action(target_policy)
            )

            if tick % 5 == 0:
                writer.writerow(
                    [
                        "tick",
                        time.monotonic(),
                        *command,
                        *observation,
                        *raw_action,
                        *target_policy,
                    ]
                )
                log_file.flush()
            if tick % 25 == 0:
                print(
                    f"\r命令 vx/vy/wz={command[0]:+.2f}/{command[1]:+.2f}/{command[2]:+.2f} "
                    f"action|max|={np.max(np.abs(raw_action)):.2f}",
                    end="",
                    flush=True,
                )
            tick += 1
            deadline += period
            delay = deadline - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            elif delay < -0.1:
                raise RuntimeError(f"策略循环严重超时: {-delay * 1000.0:.1f} ms")


def offline_check(config: RunConfig) -> None:
    policy = NumpyPolicy(
        config.project_root / "models" / "go2_mlp_policy_weights.npz",
        config.project_root / "models" / "go2_mlp_policy.pt",
    )
    obs = build_observation(
        np.zeros(3, dtype=np.float32),
        np.asarray([1.0, 0.0, 0.0, 0.0], dtype=np.float32),
        np.zeros(3, dtype=np.float32),
        DEFAULT_Q,
        np.zeros(12, dtype=np.float32),
        np.zeros(12, dtype=np.float32),
    )
    action = policy.infer(obs)
    print("离线模型检查通过")
    print(f"  input={obs.shape}, output={action.shape}, action|max|={np.max(np.abs(action)):.4f}")
    print(f"  model={config.project_root / 'models' / 'go2_mlp_policy.pt'}")


def run(config: RunConfig) -> None:
    if config.command_mode == "external":
        raise ValueError(
            "external 命令模式必须通过 go2_policy_api.create_controller() 使用，"
            "不能进入旧的终端控制循环"
        )
    # Check the offline physics gate before touching any network interface.
    if config.run_mode == "control":
        _validate_sim2sim_gate(config)
    elif config.run_mode == "harness_control":
        _validate_sim2sim_gate(config, allow_fidelity_failure=True)
    _validate_config(config)
    if config.run_mode == "offline":
        offline_check(config)
        return

    print(f"网卡: {config.network_interface}; {_ping(config.robot_ip)}")
    policy = NumpyPolicy(
        config.project_root / "models" / "go2_mlp_policy_weights.npz",
        config.project_root / "models" / "go2_mlp_policy.pt",
    )
    bridge = Go2SDKBridge(
        config.project_root,
        config.network_interface,
        config.domain_id,
        publish_hz=500.0,
        state_timeout_s=config.state_timeout_seconds,
        damping_kd=config.damping_kd,
    )
    print("只读等待 rt/lowstate（此阶段不发布 lowcmd）...")
    state = bridge.wait_for_state(timeout_s=10.0)
    _validate_state(state, config)
    _print_state(state)
    print(
        f"开始 {config.link_qualification_seconds:.1f} 秒 LowState 连续性检测；"
        "此阶段仍不发布 LowCmd..."
    )
    _qualify_lowstate_link(bridge, config)

    if config.run_mode == "preflight":
        print("\n预检通过；全程未发布 lowcmd、未释放高层运动服务。")
        print("请核对上面的关节姿态/索引后，再把 RUN_MODE 改为 'control'。")
        return

    harness_experiment = config.run_mode == "harness_control"
    if harness_experiment:
        print(
            "\n警告：进入 WiFi/吊架功能实验模式。部署一致性门禁未通过；"
            "吊架必须能够承受机器狗完全泄力。"
        )
    if config.require_supported_robot:
        arm_phrase = "ARM GO2 WIFI HARNESS" if harness_experiment else "ARM GO2"
        confirmation = input(
            "\n确认机器人已由可靠吊架/支撑保护、人员远离、原装遥控器在手。\n"
            f"输入完全一致的 {arm_phrase} 才会继续: "
        )
        if confirmation != arm_phrase:
            raise RuntimeError("未完成安全确认；未发布 lowcmd")

    handoff = bridge.check_or_release_motion_mode(config.auto_release_sport_mode)
    state = bridge.wait_for_state(timeout_s=3.0)
    if handoff == "stand_down_released":
        print("已释放高层服务，等待 StandDown 动作完全静止...")
        state = _wait_for_stationary_state(bridge, config)
    _validate_state(state, config)
    max_pose_delta = float(np.max(np.abs(sdk_to_policy(state.q_sdk) - DEFAULT_Q)))
    needs_fix_stand = handoff == "stand_down_released" or max_pose_delta > 0.85
    if needs_fix_stand:
        _validate_fix_stand_start(state)
        print(
            "\n高层服务已释放，机器人处于趴姿/被动状态；"
            f"当前姿态与训练站姿最大差 {max_pose_delta:.3f} rad。"
        )
        fix_confirmation = input(
            "再次确认机器人由可靠吊架承重、四条腿完全离地且急停在手。\n"
            "输入完全一致的 START FIX STAND 才会开始低层分阶段起身: "
        )
        if fix_confirmation != "START FIX STAND":
            raise RuntimeError("未确认 FixStand；未发布 lowcmd")
        # The operator may spend time inspecting the robot at the prompt.
        # Never energize the joints using a state captured before that wait.
        state = bridge.wait_for_state(timeout_s=3.0)
        _validate_state(state, config)
        _validate_fix_stand_start(state)

    bridge.start_publisher()
    try:
        print("低层链路已接管；先保持当前关节。")
        bridge.set_position(state.q_sdk, kp=min(config.kp, 10.0), kd=max(config.kd, 1.0))
        time.sleep(1.0)
        if needs_fix_stand:
            _run_fix_stand(bridge, state.q_sdk, config)
        else:
            print("当前已接近训练站姿，缓慢插值到策略默认姿态。")
            _ramp_position(
                bridge,
                state.q_sdk,
                policy_to_sdk(DEFAULT_Q),
                config.stand_ramp_seconds,
                config.kp,
                max(config.kd, 1.0),
                config,
            )
        print("保持训练默认姿态，检查实体关节是否真正收敛...")
        _wait_for_stand_convergence(bridge, config)
        policy_phrase = (
            "START WIFI HARNESS POLICY" if harness_experiment else "START POLICY"
        )
        second_confirmation = _input_while_safe(
            bridge,
            "\n站姿插值完成。请在 60 秒内确认姿态/关节方向，"
            f"输入 {policy_phrase}: ",
            timeout_s=60.0,
            config=config,
        )
        if second_confirmation != policy_phrase:
            print("未启动策略，进入阻尼停止。")
            return
        print("保持默认站姿和 Kp/Kd，先执行不下发 actor 目标的影子预检...")
        _policy_shadow_precheck(bridge, policy, config)
        _run_policy(bridge, policy, config)
    finally:
        print("\n正在发送被动阻尼命令 1 秒，然后停止发布；不会自动恢复 sport_mode。")
        bridge.stop(damping_seconds=1.0)

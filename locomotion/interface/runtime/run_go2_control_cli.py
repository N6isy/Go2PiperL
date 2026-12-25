#!/usr/bin/env python3
"""Shell-configured Go2 policy startup followed by timed terminal commands."""

from __future__ import annotations

import math
import os
from dataclasses import dataclass, replace
from pathlib import Path
import shlex
import sys
import threading
import time
from typing import Mapping, Optional


PROJECT_ROOT = Path(__file__).resolve().parent
LOCAL_DEPENDENCIES = PROJECT_ROOT / ".python_deps"
if LOCAL_DEPENDENCIES.is_dir():
    sys.path.insert(0, str(LOCAL_DEPENDENCIES))

from run_go2_policy import build_config  # noqa: E402
from sim2real.controller import (  # noqa: E402
    ControlStatus,
    ControllerPhase,
    Go2PolicyController,
    VelocityCommand,
)
from sim2real.runner import RunConfig  # noqa: E402


@dataclass(frozen=True)
class ShellSettings:
    run_mode: str
    network_interface: str
    robot_ip: str
    domain_id: int
    safety_confirmed: bool
    initial_vx: float
    initial_wz: float
    initial_duration_s: float
    command_timeout_s: float
    refresh_hz: float
    max_command_duration_s: float


@dataclass(frozen=True)
class TimedCommand:
    vx: float
    wz: float
    duration_s: float
    description: str


@dataclass(frozen=True)
class OperatorCommand:
    action: str
    timed: Optional[TimedCommand] = None


def _finite_float(environ: Mapping[str, str], name: str, default: str) -> float:
    raw = environ.get(name, default)
    try:
        value = float(raw)
    except ValueError as exc:
        raise ValueError(f"{name}={raw!r} 不是有效数字") from exc
    if not math.isfinite(value):
        raise ValueError(f"{name} 必须是有限数值")
    return value


def load_shell_settings(environ: Mapping[str, str] = os.environ) -> ShellSettings:
    """Load the values exported by ``run_go2_control.sh`` without any I/O."""
    try:
        domain_id = int(environ.get("GO2_DOMAIN_ID", "0"))
    except ValueError as exc:
        raise ValueError("GO2_DOMAIN_ID 必须是整数") from exc
    settings = ShellSettings(
        run_mode=environ.get("GO2_RUN_MODE", "harness_control"),
        network_interface=environ.get("GO2_NETWORK_INTERFACE", "wlo1"),
        robot_ip=environ.get("GO2_ROBOT_IP", "192.168.123.20"),
        domain_id=domain_id,
        safety_confirmed=environ.get("GO2_SAFETY_CONFIRMED", "").upper() == "YES",
        initial_vx=_finite_float(environ, "GO2_INITIAL_VX", "0.0"),
        initial_wz=_finite_float(environ, "GO2_INITIAL_WZ", "0.0"),
        initial_duration_s=_finite_float(
            environ, "GO2_INITIAL_DURATION_S", "0.0"
        ),
        command_timeout_s=_finite_float(
            environ, "GO2_COMMAND_TIMEOUT_S", "0.5"
        ),
        refresh_hz=_finite_float(environ, "GO2_COMMAND_REFRESH_HZ", "10.0"),
        max_command_duration_s=_finite_float(
            environ, "GO2_MAX_COMMAND_DURATION_S", "30.0"
        ),
    )
    if settings.run_mode not in {"control", "harness_control"}:
        raise ValueError("GO2_RUN_MODE 必须是 control 或 harness_control")
    if not settings.network_interface:
        raise ValueError("GO2_NETWORK_INTERFACE 不能为空")
    if not 0 <= settings.domain_id <= 232:
        raise ValueError("GO2_DOMAIN_ID 必须在 0 到 232 之间")
    if not settings.safety_confirmed:
        raise ValueError(
            "GO2_SAFETY_CONFIRMED 必须明确设为 YES，表示吊架/安全区/急停已就绪"
        )
    if settings.initial_duration_s < 0.0:
        raise ValueError("GO2_INITIAL_DURATION_S 不能为负数")
    if not 0.1 <= settings.command_timeout_s <= 5.0:
        raise ValueError("GO2_COMMAND_TIMEOUT_S 必须在 0.1 到 5.0 秒之间")
    if not 2.0 <= settings.refresh_hz <= 50.0:
        raise ValueError("GO2_COMMAND_REFRESH_HZ 必须在 2 到 50Hz 之间")
    if not 0.1 <= settings.max_command_duration_s <= 300.0:
        raise ValueError("GO2_MAX_COMMAND_DURATION_S 必须在 0.1 到 300 秒之间")
    if settings.initial_duration_s > settings.max_command_duration_s:
        raise ValueError(
            "GO2_INITIAL_DURATION_S 超过 GO2_MAX_COMMAND_DURATION_S"
        )
    return settings


def build_runtime_config(settings: ShellSettings) -> RunConfig:
    """Apply shell network/mode choices while retaining audited controller values."""
    config = replace(
        build_config(),
        run_mode=settings.run_mode,
        network_interface=settings.network_interface,
        robot_ip=settings.robot_ip,
        domain_id=settings.domain_id,
        command_mode="external",
    )
    if settings.run_mode == "control":
        # The existing base file is configured for the WiFi harness experiment.
        # Tighten it automatically when the shell selects formal wired control.
        config = replace(
            config,
            max_lowstate_gap_seconds=min(config.max_lowstate_gap_seconds, 0.05),
            stand_convergence_q_tolerance_rad=min(
                config.stand_convergence_q_tolerance_rad, 0.25
            ),
        )
    return config


def _parse_float(token: str, name: str) -> float:
    try:
        value = float(token)
    except ValueError as exc:
        raise ValueError(f"{name}={token!r} 不是有效数字") from exc
    if not math.isfinite(value):
        raise ValueError(f"{name} 必须是有限数值")
    return value


def _validate_duration(duration_s: float, maximum_s: float) -> None:
    if not 0.0 < duration_s <= maximum_s:
        raise ValueError(f"时间必须在 0 到 {maximum_s:g} 秒之间")


def parse_operator_command(line: str, maximum_duration_s: float) -> OperatorCommand:
    """Parse one terminal command; parsing itself never touches the robot."""
    tokens = shlex.split(line.strip())
    if not tokens:
        return OperatorCommand("empty")
    verb = tokens[0].lower()
    if verb in {"help", "帮助", "?"}:
        return OperatorCommand("help")
    if verb in {"status", "状态"}:
        return OperatorCommand("status")
    if verb in {"stop", "停止"}:
        return OperatorCommand("stop")
    if verb in {"quit", "exit", "退出"}:
        return OperatorCommand("quit")
    if verb in {"estop", "急停"}:
        return OperatorCommand("estop")
    if verb in {"forward", "前进"}:
        if len(tokens) != 3:
            raise ValueError("用法: forward <vx_m/s> <时间_s>")
        vx = _parse_float(tokens[1], "vx")
        duration_s = _parse_float(tokens[2], "时间")
        _validate_duration(duration_s, maximum_duration_s)
        return OperatorCommand(
            "timed",
            TimedCommand(vx, 0.0, duration_s, "直线运动"),
        )
    if verb in {"turn", "转弯", "转向"}:
        if len(tokens) != 3:
            raise ValueError("用法: turn <wz_rad/s> <时间_s>")
        wz = _parse_float(tokens[1], "wz")
        duration_s = _parse_float(tokens[2], "时间")
        _validate_duration(duration_s, maximum_duration_s)
        return OperatorCommand(
            "timed",
            TimedCommand(0.0, wz, duration_s, "原地转向"),
        )
    if verb in {"move", "运动"}:
        if len(tokens) != 4:
            raise ValueError("用法: move <vx_m/s> <wz_rad/s> <时间_s>")
        vx = _parse_float(tokens[1], "vx")
        wz = _parse_float(tokens[2], "wz")
        duration_s = _parse_float(tokens[3], "时间")
        _validate_duration(duration_s, maximum_duration_s)
        return OperatorCommand(
            "timed",
            TimedCommand(vx, wz, duration_s, "直线+转向"),
        )
    raise ValueError(f"未知命令 {tokens[0]!r}；输入 help 查看用法")


class StatusPrinter:
    """Print lifecycle changes without flooding the terminal at policy rate."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._last: Optional[tuple[object, ...]] = None

    def __call__(self, status: ControlStatus) -> None:
        current = (status.phase, status.message, status.error)
        with self._lock:
            if current == self._last:
                return
            self._last = current
        suffix = f"；error={status.error}" if status.error else ""
        print(f"\n[状态] {status.phase.value}: {status.message}{suffix}", flush=True)


def _print_velocity_result(result: VelocityCommand) -> None:
    clipped = "（已按安全上限裁剪）" if result.clipped else ""
    print(
        f"[控制] 请求 vx={result.requested_vx:+.3f}m/s, "
        f"wz={result.requested_wz:+.3f}rad/s；"
        f"实际命令 vx={result.applied_vx:+.3f}, wz={result.applied_wz:+.3f}"
        f"{clipped}",
        flush=True,
    )


def execute_timed_command(
    controller: Go2PolicyController,
    command: TimedCommand,
    refresh_hz: float,
) -> None:
    """Refresh one command until its duration expires, then retain policy standing."""
    result = controller.command(command.vx, command.wz)
    _print_velocity_result(result)
    print(f"[执行] {command.description} {command.duration_s:.2f}s", flush=True)
    period = 1.0 / refresh_hz
    deadline = time.monotonic() + command.duration_s
    while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0.0:
            break
        time.sleep(min(period, remaining))
        status = controller.get_status()
        if status.phase == ControllerPhase.FAULT:
            raise RuntimeError(status.error or "policy 控制线程故障")
        controller.set_velocity(command.vx, command.wz)
    stopped = controller.stop_motion()
    _print_velocity_result(stopped)
    print("[完成] 定时命令结束；速度已归零，policy 继续站立。", flush=True)


def print_help(maximum_duration_s: float) -> None:
    print(
        "\n可用命令（正 wz=左转，负 wz=右转）：\n"
        "  forward <vx_m/s> <时间_s>       直线前进/后退\n"
        "  turn <wz_rad/s> <时间_s>        原地左转/右转\n"
        "  move <vx_m/s> <wz_rad/s> <时间_s> 同时前进和转向\n"
        "  stop                            速度归零，policy 保持站立\n"
        "  status                          输出当前状态\n"
        "  quit                            退出 LowCmd 并进入阻尼\n"
        "  estop                           立即请求阻尼急停\n"
        f"单条命令最长 {maximum_duration_s:g}s；中文命令“前进/转弯/停止/状态/退出/急停”也可用。"
    )


def _print_status(status: ControlStatus) -> None:
    print(
        f"[状态详情] phase={status.phase.value}, running={status.running}, "
        f"vx/wz={status.applied_vx:+.3f}/{status.applied_wz:+.3f}, "
        f"timeout={status.command_timed_out}, tilt={status.tilt_deg}, "
        f"temp={status.max_temperature_c}, lowstate_age={status.lowstate_age_s}, "
        f"initialized={status.initialized_this_start}, error={status.error}"
    )


def main() -> int:
    settings = load_shell_settings()
    config = build_runtime_config(settings)
    controller = Go2PolicyController(
        config,
        safety_confirmed=settings.safety_confirmed,
        command_timeout_s=settings.command_timeout_s,
        on_status=StatusPrinter(),
    )
    emergency = False
    try:
        print(
            "启动配置："
            f"mode={settings.run_mode}, interface={settings.network_interface}, "
            f"initial vx/wz/time={settings.initial_vx:+.3f}/"
            f"{settings.initial_wz:+.3f}/{settings.initial_duration_s:.2f}s"
        )
        if settings.initial_duration_s > 0.0:
            execute_timed_command(
                controller,
                TimedCommand(
                    settings.initial_vx,
                    settings.initial_wz,
                    settings.initial_duration_s,
                    "shell 初始命令",
                ),
                settings.refresh_hz,
            )
        else:
            controller.start()
            controller.stop_motion()
            print("[完成] 初始时间为0；policy 已启动并保持零速度站立。")

        print_help(settings.max_command_duration_s)
        while True:
            try:
                parsed = parse_operator_command(
                    input("\ngo2> "), settings.max_command_duration_s
                )
            except ValueError as exc:
                print(f"[输入错误] {exc}")
                continue
            if parsed.action == "empty":
                continue
            if parsed.action == "help":
                print_help(settings.max_command_duration_s)
            elif parsed.action == "status":
                _print_status(controller.get_status())
            elif parsed.action == "stop":
                _print_velocity_result(controller.stop_motion())
                print("[完成] 速度已归零，policy 继续站立。")
            elif parsed.action == "timed":
                assert parsed.timed is not None
                execute_timed_command(controller, parsed.timed, settings.refresh_hz)
            elif parsed.action == "estop":
                emergency = True
                controller.emergency_stop()
                print("[急停] 已进入阻尼模式；机器狗会变软。")
                return 2
            elif parsed.action == "quit":
                break
    except (EOFError, KeyboardInterrupt):
        print("\n[退出] 收到终端中断；速度归零后退出 LowCmd。")
    finally:
        if not emergency:
            if controller.is_running:
                controller.stop_motion()
            controller.shutdown()
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except Exception as exc:
        raise SystemExit(f"\n真机控制终止：{type(exc).__name__}: {exc}") from exc

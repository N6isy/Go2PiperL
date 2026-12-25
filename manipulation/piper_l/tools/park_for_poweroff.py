#!/usr/bin/env python3
"""将 PiPER-L 轻柔折叠靠稳至用户实测断电收纳位 [0.0°, 1.0°, -1.0°, 0.0°, 27.0°, 0.0°]。

安全纪律：
- 必须显式传入 --execute --confirm SUPERVISED_PIPER_L_POWEROFF_PARK；
- 示教模式或驱动故障直接 Fail-Closed 拒动；
- 先把 J1/J4/J6 回正并提前抬腕 J5 -> +27.0°，再以 8% 柔速放下大臂 J2 -> 1.0°、小臂 J3 -> -1.0°；
- 到位后保持使能（绝不自动失能、不乱动夹爪），由操作员直接安全关闭机械臂电源。
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import signal
import sys
import time
from typing import Any

PARK_TOKEN = "SUPERVISED_PIPER_L_POWEROFF_PARK"
PARK_POSE_DEG: tuple[float, float, float, float, float, float] = (0.0, 1.0, -1.0, 0.0, 27.0, 0.0)
PARK_POSE_RAD: tuple[float, float, float, float, float, float] = tuple(math.radians(x) for x in PARK_POSE_DEG)


def build_park_waypoints(current_rad: list[float]) -> list[tuple[str, list[float]]]:
    """根据当前六轴角度生成两段防磕碰轻柔收折路点：先回正并抬腕 J5，再慢放 J2/J3 靠稳限位。"""
    if len(current_rad) != 6 or not all(math.isfinite(float(x)) for x in current_rad):
        raise ValueError("当前六轴关节反馈无效")
    cur = [float(x) for x in current_rad]
    goal = list(PARK_POSE_RAD)
    max_err_deg = math.degrees(max(abs(a - b) for a, b in zip(cur, goal)))
    if max_err_deg <= 2.5:
        return [("park_final_settle", goal)]

    # 第 1 段：保持当前安全 J2/J3 高度（至少不低于软限位），先把 J1/J4/J6 回 0°、J5 抬至 +27° 避开后背与线束
    j2_safe = max(math.radians(1.0), min(math.radians(175.0), cur[1]))
    j3_safe = min(math.radians(-1.0), max(math.radians(-165.0), cur[2]))
    prep = [0.0, j2_safe, j3_safe, 0.0, goal[4], 0.0]
    need_prep = (
        abs(cur[0]) > math.radians(5.0)
        or abs(cur[3]) > math.radians(8.0)
        or abs(cur[5]) > math.radians(8.0)
        or cur[4] < math.radians(15.0)
    )
    waypoints: list[tuple[str, list[float]]] = []
    if need_prep and max(abs(a - b) for a, b in zip(cur, prep)) > math.radians(2.0):
        waypoints.append(("park_align_wrist_and_base", prep))
    waypoints.append(("park_fold_to_rest", goal))
    return waypoints


def _check_arm_ready_for_park(status_msg: Any) -> None:
    if status_msg is None:
        return
    ctrl_mode = int(getattr(status_msg, "ctrl_mode", 0))
    teach_status = int(getattr(status_msg, "teach_status", 0))
    arm_status = int(getattr(status_msg, "arm_status", 0))
    if ctrl_mode == 2 or teach_status == 1:
        raise RuntimeError("机械臂当前处于示教模式 (TEACHING_MODE)，请先退出示教并重新使能后再执行 park")
    if arm_status not in (0, 1, 2, 3, 4):
        raise RuntimeError(f"机械臂处于异常状态 arm_status={arm_status}，拒绝执行关机收纳")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--channel", default="can0")
    ap.add_argument("--speed-percent", type=int, default=8)
    ap.add_argument("--output", type=Path, required=True)
    ap.add_argument("--execute", action="store_true")
    ap.add_argument("--confirm", default="")
    args = ap.parse_args()

    if not args.execute or args.confirm != PARK_TOKEN:
        raise SystemExit(f"拒绝执行运动：需要显式传入 --execute --confirm {PARK_TOKEN}")

    from pyAgxArm import AgxArmFactory, ArmModel, create_agx_arm_config

    stop_requested = False

    def _on_sig(_sig, _frame) -> None:
        nonlocal stop_requested
        stop_requested = True

    signal.signal(signal.SIGINT, _on_sig)
    signal.signal(signal.SIGTERM, _on_sig)

    args.output.mkdir(parents=True, exist_ok=True)
    log_path = args.output / "park_execute.jsonl"

    def log_row(phase: str, data: dict[str, Any]) -> None:
        with log_path.open("a", encoding="utf-8") as f:
            f.write(json.dumps(dict(wall_s=time.time(), phase=phase, data=data), ensure_ascii=False) + "\n")

    cfg = create_agx_arm_config(
        robot=ArmModel.PIPER_L,
        firmeware_version="v189",
        interface="socketcan",
        channel=str(args.channel),
    )
    arm = AgxArmFactory.create_arm(cfg)

    def read_joints(timeout_s: float = 2.0) -> list[float]:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            msg = arm.get_joint_angles()
            if msg is not None and getattr(msg, "msg", None) is not None and len(msg.msg) == 6:
                return [float(v) for v in msg.msg]
            time.sleep(0.025)
        raise RuntimeError("读取 PiPER-L 关节反馈超时 (can0)")

    def move_to_waypoint(name: str, target_rad: list[float], spd: int, tol_deg: float = 1.6, timeout_s: float = 20.0) -> list[float]:
        if stop_requested:
            raise KeyboardInterrupt("收到停止信号，保持当前关节位姿")
        arm.set_speed_percent(int(spd))
        arm.set_motion_mode("j")
        tol_rad = math.radians(tol_deg)
        deadline = time.monotonic() + timeout_s
        stable = 0
        err = float("inf")
        while time.monotonic() < deadline:
            if stop_requested:
                cur_now = read_joints(0.5)
                arm.move_j(cur_now)
                raise KeyboardInterrupt("收到停止信号，已保持当前关节位姿")
            arm.move_j(target_rad)
            cur = read_joints(1.0)
            err = max(abs(a - b) for a, b in zip(cur, target_rad))
            if err <= tol_rad:
                stable += 1
                if stable >= 2:
                    log_row(f"reached_{name}", dict(joints_deg=[round(math.degrees(x), 2) for x in cur], max_err_deg=round(math.degrees(err), 3)))
                    return cur
            else:
                stable = 0
            time.sleep(0.035)
        raise RuntimeError(f"关机收纳阶段 {name} 到位超时（最大误差 {math.degrees(err):.2f}°）")

    arm.connect()
    try:
        time.sleep(0.25)
        st = arm.get_arm_status()
        _check_arm_ready_for_park(getattr(st, "msg", None) if st is not None else None)
        arm.set_joint_limits_enabled(True)
        time.sleep(0.15)
        arm.enable()
        time.sleep(0.15)

        q_start = read_joints(2.0)
        log_row("park_start", dict(joints_deg=[round(math.degrees(x), 2) for x in q_start]))
        waypoints = build_park_waypoints(q_start)
        spd = max(4, min(12, int(args.speed_percent)))
        q_final = q_start
        for name, target in waypoints:
            q_final = move_to_waypoint(name, target, spd=spd)

        summary = dict(
            status="POWEROFF_PARK_HELD",
            target_deg=list(PARK_POSE_DEG),
            final_deg=[round(math.degrees(x), 2) for x in q_final],
            arm_enabled=True,
            wall_s=time.time(),
        )
        (args.output / "result.json").write_text(json.dumps(summary, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
        print(
            f"[PARK] 六轴已轻柔靠稳至断电收纳位 {summary['final_deg']}°（保持使能，现在可以直接安全关闭机械臂电源）",
            flush=True,
        )
        return 0
    finally:
        # 绝不自动失能，保持使能等待操作员关闭电源
        try:
            arm.disconnect()
        except Exception:
            pass


if __name__ == "__main__":
    raise SystemExit(main())

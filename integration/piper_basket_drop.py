#!/usr/bin/env python3
"""携物返篮到达篮前精停位置后的自动投放执行器（Go2 趴下 -> PiPER-L 前伸离狗头前 30cm -> 开爪投物 -> 收回贴背位）。

运动学依据（官方 PiPER-L URDF + go2_stationary_scene.json 狗头前端 x=+0.340m）：
- 贴背平衡位 READY_JOINTS_DEG   = (0.0, 61.0,  -6.0, 0.0, -50.0, 0.0) -> tcp=(+0.327, 0.000, +0.207)m
- 过头中继位 TRANSIT_JOINTS_DEG = (0.0, 90.0, -75.0, 0.0,  20.0, 0.0) -> 稳稳高出狗头与前视相机上方
- 投放前伸位 DROP_JOINTS_DEG    = (0.0, 120.0, -110.0, 0.0, 55.0, 0.0) -> tcp=(+0.642, 0.000, +0.190)m
  （离狗头最前端 +0.340m 正前方整整 +30.2cm，夹爪自然朝下略前倾 30°，高于 23cm 篮沿约 18cm）

安全门禁：
1. 默认只读干跑（不发送任何运动）；真机执行必须传 ``--execute --confirm PIPER_BASKET_DROP``；
2. 先调用 ``go2_posture.sh lie`` 让 Go2 安全趴下并核验 ``mode in (5, 7)`` 且 ``error_code == 0``，
   绝不在站立态下前伸重臂导致前栽；
3. 通过 ``ssh <board> docker exec -i <container> python3 -`` 在板端本地 ``can0`` 以低速（12%）
   经由 ``pyAgxArm`` 官方 SDK 执行前伸、开爪（92mm）与原路收回，不修改板端任何文件。
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import subprocess
import sys


READY_JOINTS_DEG: tuple[float, ...] = (0.0, 61.0, -6.0, 0.0, -50.0, 0.0)
TRANSIT_JOINTS_DEG: tuple[float, ...] = (0.0, 90.0, -75.0, 0.0, 20.0, 0.0)
DROP_JOINTS_DEG: tuple[float, ...] = (0.0, 120.0, -110.0, 0.0, 55.0, 0.0)

# 与官方 PiPER-L URDF 限位一致
JOINT_LIMITS_DEG: tuple[tuple[float, float], ...] = (
    (-150.0, 150.0),
    (0.0, 180.0),
    (-170.0, 0.0),
    (-127.0, 127.0),
    (-89.5, 89.5),
    (-170.0, 170.0),
)


@dataclass(frozen=True, slots=True)
class BasketDropPlan:
    ready_deg: tuple[float, ...] = READY_JOINTS_DEG
    transit_deg: tuple[float, ...] = TRANSIT_JOINTS_DEG
    drop_deg: tuple[float, ...] = DROP_JOINTS_DEG
    speed_percent: int = 18
    open_width_m: float = 0.092
    open_force_n: float = 1.0
    release_hold_s: float = 0.6
    return_to_ready: bool = True


def validate_drop_plan(plan: BasketDropPlan) -> None:
    """校验所有投放路径点严格在 PiPER-L 关节限位内且速度/夹爪开度有界。"""
    for label, q_deg in (
        ("ready", plan.ready_deg),
        ("transit", plan.transit_deg),
        ("drop", plan.drop_deg),
    ):
        if len(q_deg) != 6 or not all(math.isfinite(v) for v in q_deg):
            raise ValueError(f"{label} 关节角必须为 6 个有限数值")
        for idx, (val, (lo, hi)) in enumerate(zip(q_deg, JOINT_LIMITS_DEG), start=1):
            if not (lo <= val <= hi):
                raise ValueError(
                    f"{label} J{idx}={val:.1f}° 超出 PiPER-L 限位 [{lo:.1f}°, {hi:.1f}°]"
                )
    if not (5 <= int(plan.speed_percent) <= 25):
        raise ValueError(f"投放速度百分比必须在 [5, 25] 内，收到 {plan.speed_percent}")
    if not (0.05 <= float(plan.open_width_m) <= 0.10):
        raise ValueError(f"开爪宽度必须在 [0.05, 0.10] m 内，收到 {plan.open_width_m}")
    if not (0.2 <= float(plan.release_hold_s) <= 5.0):
        raise ValueError(f"开爪停留时间必须在 [0.2, 5.0] s 内，收到 {plan.release_hold_s}")


def build_board_drop_script(plan: BasketDropPlan) -> str:
    """生成在板端 Docker 容器内本地 can0 执行的 pyAgxArm 前伸投放脚本（不落盘、不改板端文件）。"""
    validate_drop_plan(plan)
    payload = {
        "transit_rad": [math.radians(v) for v in plan.transit_deg],
        "drop_rad": [math.radians(v) for v in plan.drop_deg],
        "ready_rad": [math.radians(v) for v in plan.ready_deg],
        "speed_percent": int(plan.speed_percent),
        "open_width_m": float(plan.open_width_m),
        "open_force_n": float(plan.open_force_n),
        "release_hold_s": float(plan.release_hold_s),
        "return_to_ready": bool(plan.return_to_ready),
    }
    payload_json = json.dumps(payload, separators=(",", ":"))
    return f"""
import json, math, sys, time
from pyAgxArm import AgxArmFactory, ArmModel, create_agx_arm_config

CFG = json.loads({payload_json!r})
cfg = create_agx_arm_config(
    robot=ArmModel.PIPER_L,
    firmeware_version="v189",
    interface="socketcan",
    channel="can0",
)
arm = AgxArmFactory.create_arm(cfg)
effector = arm.init_effector("agx_gripper")

def read_joints(timeout_s=2.0):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        msg = arm.get_joint_angles()
        if msg is not None and getattr(msg, "msg", None) is not None and len(msg.msg) == 6:
            return [float(v) for v in msg.msg]
        time.sleep(0.03)
    raise RuntimeError("无法读取 PiPER-L 关节反馈（can0）")

def wait_reached(target_rad, tol_deg=1.5, timeout_s=15.0):
    tol_rad = math.radians(tol_deg)
    deadline = time.monotonic() + timeout_s
    stable = 0
    err = float("inf")
    while time.monotonic() < deadline:
        arm.move_j(target_rad)
        cur = read_joints(1.0)
        err = max(abs(a - b) for a, b in zip(cur, target_rad))
        if err <= tol_rad:
            stable += 1
            if stable >= 3:
                return cur
        else:
            stable = 0
        time.sleep(0.04)
    raise RuntimeError(f"机械臂关节到位超时（最大误差 {{math.degrees(err):.2f}} deg）")

arm.connect()
arm_moved = False
arm_stowed = False
try:
    arm.set_joint_limits_enabled(True)
    time.sleep(0.4)
    arm.enable()
    time.sleep(0.3)
    arm.set_speed_percent(CFG["speed_percent"])
    arm.set_motion_mode("j")
    time.sleep(0.1)
    q_start = read_joints(2.0)

    # 1. 经抬高中继点越过狗头上方
    arm_moved = True
    q_transit = wait_reached(CFG["transit_rad"], tol_deg=2.0, timeout_s=15.0)
    # 2. 前伸至离狗头前端 30cm 上方投放点
    q_drop = wait_reached(CFG["drop_rad"], tol_deg=1.5, timeout_s=15.0)
    # 3. 打开夹爪投放物体
    for _ in range(5):
        effector.move_gripper_m(value=CFG["open_width_m"], force=CFG["open_force_n"])
        time.sleep(0.08)
    time.sleep(CFG["release_hold_s"])

    # 4. 经抬高中继点原路安全收回贴背平衡位
    q_final = q_drop
    if CFG["return_to_ready"]:
        wait_reached(CFG["transit_rad"], tol_deg=2.0, timeout_s=15.0)
        q_final = wait_reached(CFG["ready_rad"], tol_deg=1.5, timeout_s=15.0)
        arm_stowed = True

    print(json.dumps({{
        "ok": True,
        "q_start_deg": [round(math.degrees(v), 2) for v in q_start],
        "q_drop_deg": [round(math.degrees(v), 2) for v in q_drop],
        "q_final_deg": [round(math.degrees(v), 2) for v in q_final],
        "open_width_m": CFG["open_width_m"],
    }}, ensure_ascii=False), flush=True)
except Exception as exc:
    retreat_ok = False
    retreat_err = ""
    if arm_moved and not arm_stowed:
        try:
            arm.set_speed_percent(min(12, int(CFG["speed_percent"])))
            arm.set_motion_mode("j")
            wait_reached(CFG["transit_rad"], tol_deg=3.0, timeout_s=15.0)
            wait_reached(CFG["ready_rad"], tol_deg=2.0, timeout_s=15.0)
            retreat_ok = True
        except Exception as rec_exc:
            retreat_err = repr(rec_exc)
    print(json.dumps({{
        "ok": False,
        "error": repr(exc),
        "auto_retreat_ok": retreat_ok,
        "auto_retreat_error": retreat_err,
    }}, ensure_ascii=False), file=sys.stderr, flush=True)
    raise
finally:
    try:
        arm.disconnect()
    except Exception:
        pass
""".strip()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--confirm", default="")
    parser.add_argument("--board-host", default=os.environ.get("GO2_BOARD_HOST", "lzq@192.168.123.117"))
    parser.add_argument("--container", default="piper-l-runtime-20261117")
    parser.add_argument("--transport", choices=("wireless", "wired"), default="wireless")
    parser.add_argument("--speed-percent", type=int, default=18)
    parser.add_argument("--open-width-m", type=float, default=0.092)
    parser.add_argument("--release-hold-s", type=float, default=0.6)
    parser.add_argument("--skip-lie", action="store_true", help="Go2 已经处于趴卧态时跳过 StandDown")
    parser.add_argument("--no-return-ready", action="store_true", help="开爪后不收回贴背位（默认自动收回）")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    plan = BasketDropPlan(
        speed_percent=int(args.speed_percent),
        open_width_m=float(args.open_width_m),
        release_hold_s=float(args.release_hold_s),
        return_to_ready=not bool(args.no_return_ready),
    )
    validate_drop_plan(plan)

    if not args.execute:
        print(
            "PIPER BASKET DROP DRY-RUN: "
            f"transit={plan.transit_deg}deg -> drop={plan.drop_deg}deg (head_front +30.2cm) -> "
            f"open_gripper={plan.open_width_m*1000:.0f}mm ({plan.release_hold_s:.1f}s) -> "
            f"return_ready={plan.return_to_ready} (speed={plan.speed_percent}%)",
            flush=True,
        )
        return 0

    if args.confirm != "PIPER_BASKET_DROP":
        print("Refusing live drop: --confirm PIPER_BASKET_DROP is required.", file=sys.stderr, flush=True)
        return 2

    script_dir = Path(__file__).resolve().parent
    posture_sh = script_dir / "go2_posture.sh"
    if not args.skip_lie:
        print("Step 1/2: 发送 Go2 StandDown(1005) 安全趴下并核验 mode=5/7...", flush=True)
        lie_cmd = ["bash", str(posture_sh), "lie", f"--{args.transport}"]
        lie_res = subprocess.run(lie_cmd, check=False)
        if lie_res.returncode != 0:
            print(f"ERROR: Go2 趴下核验失败 (code={lie_res.returncode})，拒绝前伸机械臂！", file=sys.stderr, flush=True)
            return 4

    print("Step 2/2: Go2 已趴稳；启动 PiPER-L 前伸离狗头前 30cm -> 开爪投放 -> 收回贴背位...", flush=True)
    remote_code = build_board_drop_script(plan)
    ssh_cmd = [
        "ssh",
        "-S",
        "none",
        "-o",
        "BatchMode=yes",
        "-o",
        "StrictHostKeyChecking=yes",
        "-o",
        "HostKeyAlias=192.168.123.18",
        "-o",
        "ConnectTimeout=8",
        args.board_host,
        "docker",
        "exec",
        "-i",
        args.container,
        "/usr/bin/python3",
        "-",
    ]
    proc = subprocess.run(ssh_cmd, input=remote_code, text=True, capture_output=True, timeout=90)
    if proc.stdout:
        print(proc.stdout.strip(), flush=True)
    if proc.returncode != 0:
        if proc.stderr:
            print(proc.stderr.strip(), file=sys.stderr, flush=True)
        print(f"ERROR: PiPER-L 投放执行失败 (code={proc.returncode})", file=sys.stderr, flush=True)
        return 5

    print("PIPER BASKET DROP SUCCEEDED: 已趴下前伸 30cm 开爪投放并安全收回贴背平衡位。", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

#!/usr/bin/env python3
"""只读安全护航与遥测聚合：Go2 12 路腿部电机热力状态 + PiPER-L 贴背平衡姿态核验。

绝不发布任何 CAN 帧、ROS 运动话题或 Unitree Sport 控制请求。
"""

from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import sys
import time
from urllib.request import urlopen

# Unitree Go2 12 路腿部电机标准映射
GO2_LEG_GROUPS = (
    ("FR", "右前腿", ((0, "髋 Hip"), (1, "大腿 Thigh"), (2, "小腿 Calf"))),
    ("FL", "左前腿", ((3, "髋 Hip"), (4, "大腿 Thigh"), (5, "小腿 Calf"))),
    ("RR", "右后腿", ((6, "髋 Hip"), (7, "大腿 Thigh"), (8, "小腿 Calf"))),
    ("RL", "左后腿", ((9, "髋 Hip"), (10, "大腿 Thigh"), (11, "小腿 Calf"))),
)

SPORT_MODE_LABELS = {
    0: "空闲 Idle",
    1: "平衡站立 BalanceStand",
    2: "姿态控制 Pose",
    3: "步态行走 Locomotion",
    5: "卧倒过渡 LieDown",
    6: "锁腿站立 JointLock",
    7: "阻尼卧倒 Damping",
    8: "恢复站立 RecoveryStand",
}

PIPER_FIXED_CARRY_DEG = (0.0, 61.0, -6.0, 0.0, -50.0, 0.0)


def summarize_go2_thermal(
    lowstate_msg,
    sport_msg=None,
    *,
    warn_c: int = 55,
    danger_c: int = 65,
) -> dict:
    """从 unitree_go/LowState（及可选 SportModeState）提取结构化温度、力矩与电量摘要。"""
    motors_raw = list(getattr(lowstate_msg, "motor_state", []))
    legs = []
    max_temp_c = None
    max_motor_label = "未知"
    max_abs_tau_nm = 0.0
    rear_hip_taus = []

    for code, leg_title, joints in GO2_LEG_GROUPS:
        joint_items = []
        leg_max = None
        for idx, jname in joints:
            if idx < len(motors_raw):
                m = motors_raw[idx]
                temp_c = int(getattr(m, "temperature", 0))
                tau_nm = round(float(getattr(m, "tau_est", 0.0)), 2)
                level = (
                    "danger"
                    if temp_c >= danger_c
                    else ("warn" if temp_c >= warn_c else "normal")
                )
                joint_items.append(
                    {
                        "index": idx,
                        "name": jname,
                        "temp_c": temp_c,
                        "tau_nm": tau_nm,
                        "level": level,
                    }
                )
                if leg_max is None or temp_c > leg_max:
                    leg_max = temp_c
                if max_temp_c is None or temp_c > max_temp_c:
                    max_temp_c = temp_c
                    max_motor_label = f"{code} {leg_title}·{jname.split()[0]}"
                max_abs_tau_nm = max(max_abs_tau_nm, abs(tau_nm))
                if idx in (6, 9):
                    rear_hip_taus.append(abs(tau_nm))
            else:
                joint_items.append(
                    {
                        "index": idx,
                        "name": jname,
                        "temp_c": None,
                        "tau_nm": None,
                        "level": "unknown",
                    }
                )
        legs.append(
            {
                "code": code,
                "name": leg_title,
                "max_temp_c": leg_max,
                "joints": joint_items,
            }
        )

    bms = getattr(lowstate_msg, "bms_state", None)
    soc_pct = None
    battery_temp_c = None
    if bms is not None:
        raw_soc = getattr(bms, "soc", None)
        if raw_soc is not None:
            soc_pct = int(raw_soc)
        bq_ntc = list(getattr(bms, "bq_ntc", []))
        mcu_ntc = list(getattr(bms, "mcu_ntc", []))
        ntcs = [int(v) for v in (bq_ntc + mcu_ntc) if v is not None]
        if ntcs:
            battery_temp_c = max(ntcs)

    ntc1 = getattr(lowstate_msg, "temperature_ntc1", None)
    ntc2 = getattr(lowstate_msg, "temperature_ntc2", None)
    board_temp_c = (
        max(int(ntc1), int(ntc2))
        if ntc1 is not None and ntc2 is not None
        else None
    )

    sport_mode = int(getattr(sport_msg, "mode", -1)) if sport_msg is not None else None
    gait_type = int(getattr(sport_msg, "gait_type", 0)) if sport_msg is not None else None
    sport_label = SPORT_MODE_LABELS.get(sport_mode, f"模式 {sport_mode}") if sport_mode is not None else "等待运动状态"
    rear_hip_peak_tau = round(max(rear_hip_taus), 2) if rear_hip_taus else 0.0
    joint_lock_strain = bool(sport_mode == 6 and rear_hip_peak_tau >= 7.5)

    if max_temp_c is None:
        level = "unknown"
        summary = "等待电机温度数据"
    elif max_temp_c >= danger_c:
        level = "danger"
        summary = f"高温预警（{max_temp_c}°C >= {danger_c}°C）：请立即卧倒散热，禁止继续行走！"
    elif max_temp_c >= warn_c:
        level = "warn"
        summary = f"温度偏高（{max_temp_c}°C）：本轮结束后建议卧倒自然降温"
    elif joint_lock_strain:
        level = "warn"
        summary = f"注意：当前处于 Mode 6 锁腿态且后髋力矩达 {rear_hip_peak_tau:.1f} Nm，易快速升温，建议切 BalanceStand(Mode 1)"
    else:
        level = "normal"
        summary = "四足 12 路电机温度与后髋负载均处于健康区间"

    return {
        "available": max_temp_c is not None,
        "level": level,
        "warn_c": warn_c,
        "danger_c": danger_c,
        "max_temp_c": max_temp_c,
        "max_motor_label": max_motor_label,
        "max_abs_tau_nm": round(max_abs_tau_nm, 2),
        "rear_hip_peak_tau_nm": rear_hip_peak_tau,
        "joint_lock_strain": joint_lock_strain,
        "soc_pct": soc_pct,
        "battery_temp_c": battery_temp_c,
        "board_temp_c": board_temp_c,
        "sport_mode": sport_mode,
        "gait_type": gait_type,
        "sport_label": sport_label,
        "summary": summary,
        "legs": legs,
    }


def fetch_piper_monitor_state(
    url: str = "http://127.0.0.1:18868/api/state",
    timeout_s: float = 0.8,
) -> dict | None:
    """只读拉取本地 SSH 隧道转发的板端 PiPER-L 监视状态。"""
    try:
        with urlopen(url, timeout=timeout_s) as response:
            data = json.load(response)
            return data if isinstance(data, dict) else None
    except Exception:
        return None


def evaluate_piper_carry_state(
    monitor_data: dict | None,
    *,
    require_payload: bool = False,
    max_joint_delta_deg: float = 6.0,
    min_held_gripper_mm: float = 0.5,
) -> tuple[bool, str, dict]:
    """核验 PiPER-L 是否安全处于贴背平衡位（及可选携物夹持态）。"""
    if not isinstance(monitor_data, dict):
        return False, "PiPER-L 只读监视接口（127.0.0.1:18868）未连接", {}
    can_info = monitor_data.get("can") or {}
    if not can_info.get("connected"):
        return False, f"PiPER-L CAN 未就绪或过期：{can_info.get('fault') or 'stale'}", {}
    robot = monitor_data.get("robot")
    if not isinstance(robot, dict) or not isinstance(robot.get("q_deg"), list) or len(robot["q_deg"]) < 6:
        return False, "PiPER-L 关节角度反馈不可用", {}

    q_deg = [float(v) for v in robot["q_deg"][:6]]
    if not all(math.isfinite(v) for v in q_deg):
        return False, "PiPER-L 关节角度包含非有限值", {}

    deltas = [abs(a - b) for a, b in zip(q_deg, PIPER_FIXED_CARRY_DEG)]
    max_delta = max(deltas)
    gripper_mm = robot.get("gripper_width_mm")
    gripper_mm = float(gripper_mm) if isinstance(gripper_mm, (int, float)) and math.isfinite(gripper_mm) else None
    enabled_list = list(robot.get("enabled") or [])
    all_enabled = bool(enabled_list) and all(bool(x) for x in enabled_list)

    info = {
        "q_deg": [round(v, 1) for v in q_deg],
        "max_carry_delta_deg": round(max_delta, 2),
        "folded_carry": max_delta <= max_joint_delta_deg,
        "gripper_width_mm": round(gripper_mm, 1) if gripper_mm is not None else None,
        "all_enabled": all_enabled,
        "can_connected": True,
    }
    if max_delta > max_joint_delta_deg:
        return (
            False,
            f"PiPER-L 未处于贴背平衡位（最大关节偏差 {max_delta:.1f}° > {max_joint_delta_deg:.1f}°）",
            info,
        )
    if not all_enabled:
        return False, "PiPER-L 存在未使能关节，禁止 Go2 起立或移动", info
    if require_payload:
        if gripper_mm is None or gripper_mm < min_held_gripper_mm:
            return (
                False,
                f"PiPER-L 夹爪开度异常（{gripper_mm} mm < {min_held_gripper_mm:.1f} mm），疑似物体滑脱",
                info,
            )
    return True, "PiPER-L 贴背平衡姿态核验通过", info


def check_rl_bridge_thermal_file(
    state_file: Path | None = None,
    *,
    warn_c: int = 55,
    danger_c: int = 65,
    max_age_s: float = 2.0,
) -> tuple[int, str]:
    """RL 模式下直接读取本机桥接状态文件核验电机温度与 FSM 健康态，避免额外依赖 ROS /lowstate 转发。"""
    path = state_file or Path(os.environ.get("GO2_RL_BRIDGE_STATE_FILE", "/tmp/go2_rl_bridge_state.json"))
    if not path.is_file():
        return 2, f"RL 桥接遥测文件不存在 ({path})"
    try:
        st = json.loads(path.read_text(encoding="utf-8"))
    except Exception as exc:
        return 2, f"RL 桥接遥测文件不可读 ({exc})"
    if not isinstance(st, dict) or not st.get("tel_fresh"):
        return 2, "RL 桥接遥测未刷新 (tel_fresh=False)"
    age = time.time() - float(st.get("wall_ts", 0.0))
    if not (0.0 <= age <= float(max_age_s)):
        return 2, f"RL 桥接遥测已过期 (age={age:.2f}s > {max_age_s:.1f}s)"
    fsm = int(st.get("fsm", -1))
    if fsm == 4:
        return 3, "RL 底盘处于 ESTOP (fsm=4)，拒绝移动"
    max_temp = st.get("max_temp")
    if not isinstance(max_temp, (int, float)) or not math.isfinite(float(max_temp)) or float(max_temp) < 0.0:
        return 2, "RL 桥接遥测缺少有效电机温度 max_temp"
    temp_f = float(max_temp)
    soc = st.get("soc")
    soc_txt = f"{float(soc):.0f}%" if isinstance(soc, (int, float)) else "n/a"
    if temp_f >= float(danger_c):
        return 3, f"GO2 THERMAL GUARD (RL UDP): max={temp_f:.1f}°C >= {danger_c}°C battery={soc_txt} -> 高温阻断"
    level_txt = "温度偏高" if temp_f >= float(warn_c) else "健康区间"
    return 0, f"GO2 THERMAL GUARD (RL UDP): max={temp_f:.1f}°C battery={soc_txt} fsm={st.get('fsm_name')} -> {level_txt}"


def _cli_check_thermal(timeout_s: float, warn_c: int, danger_c: int) -> int:
    if str(os.environ.get("GO2_MOTION_BACKEND", "")).strip().lower() == "rl":
        rc, msg = check_rl_bridge_thermal_file(warn_c=warn_c, danger_c=danger_c)
        stream = sys.stdout if rc == 0 else sys.stderr
        print(msg, file=stream, flush=True)
        return rc
    wireless_xml = Path(__file__).resolve().parent / "config" / "cyclonedds_wireless.xml"
    if "CYCLONEDDS_URI" not in os.environ and wireless_xml.is_file():
        os.environ["CYCLONEDDS_URI"] = f"file://{wireless_xml}"

    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from unitree_go.msg import LowState, SportModeState

    rclpy.init()
    node = rclpy.create_node("go2_preflight_thermal_guard")
    holder = {"low": None, "sport": None}
    for topic in ("/lf/lowstate", "/lowstate"):
        node.create_subscription(
            LowState, topic, lambda msg: holder.__setitem__("low", msg), qos_profile_sensor_data
        )
    node.create_subscription(
        SportModeState, "/lf/sportmodestate", lambda msg: holder.__setitem__("sport", msg), qos_profile_sensor_data
    )
    deadline = time.monotonic() + timeout_s
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if holder["low"] is not None:
                break
        if holder["low"] is None:
            print("THERMAL CHECK FAILED: 未收到 Go2 /lowstate 电机温度数据", file=sys.stderr, flush=True)
            return 2
        report = summarize_go2_thermal(holder["low"], holder["sport"], warn_c=warn_c, danger_c=danger_c)
        soc_txt = f"{report['soc_pct']}%" if report["soc_pct"] is not None else "n/a"
        print(
            f"GO2 THERMAL GUARD: max={report['max_temp_c']}°C ({report['max_motor_label']}) "
            f"battery={soc_txt} mode={report['sport_label']} -> {report['summary']}",
            flush=True,
        )
        if report["level"] == "danger":
            return 3
        return 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check-thermal", action="store_true", help="发车前只读核验 Go2 电机最高温度未超限")
    parser.add_argument("--check-piper-carry", action="store_true", help="只读核验 PiPER-L 贴背平衡姿态")
    parser.add_argument("--require-payload", action="store_true", help="携物模式下同时核验夹爪开度与使能")
    parser.add_argument("--monitor-url", default="http://127.0.0.1:18868/api/state")
    parser.add_argument("--timeout", type=float, default=5.0)
    parser.add_argument("--warn-c", type=int, default=55)
    parser.add_argument("--danger-c", type=int, default=65)
    args = parser.parse_args()

    if args.check_thermal:
        rc = _cli_check_thermal(args.timeout, args.warn_c, args.danger_c)
        if rc != 0:
            return rc
    if args.check_piper_carry:
        data = fetch_piper_monitor_state(args.monitor_url, timeout_s=min(args.timeout, 2.0))
        ok, message, info = evaluate_piper_carry_state(data, require_payload=args.require_payload)
        print(f"PIPER CARRY GUARD: {message} {json.dumps(info, ensure_ascii=False)}", flush=True)
        if not ok:
            return 4
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

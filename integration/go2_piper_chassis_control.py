"""Unitree Go2 EDU + 背负 PiPER-L 六轴机械臂专属底盘 50Hz 闭环伺服与锁腿—平衡制动协议。

针对本设备实测动力学特性的核心补偿：
1. 踏步态（mode=3）正向零偏补偿：背负 PiPER-L 质心前移导致原厂平衡 MPC 在踏步态存在
   约 +0.085~+0.10 m/s 正向零偏。所有慢速推进与原地转向必须基于 50Hz /lf/sportmodestate
   实测前向速度闭环调制 Move.x，严禁开环裸发正速度导致冲过头或发 Move(0,0,0) 导致前溜；
2. 直线推进/后退 IMU 航向锁直（Heading Hold）：抵消背臂重心不对称在踏步与倒车时引发的
   自发左偏航漂移（如开环直退 1.3s 自发左转 7°）；
3. 2.3Hz 无线视觉 + 50Hz 里程计前向插值提前到站截断：消除 0.45s 帧间隔盲走过冲；
4. 到站“锁腿站立（StandUp 1004 / mode=6）-> 停稳消振 -> 切回平衡站立（BalanceStand 1002 / mode=1）”
   刚柔结合制动序列：到达目标位置瞬间用锁腿刚性吃掉机械臂前冲余晃（零顺应踏步滑行），
   待速度与角速度归零后立即切回健康的 BalanceStand 静站（避免 mode=6 久留导致后髋发热）。
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import os
from typing import Any, Callable


BALANCESTAND_API_ID = 1002
STOPMOVE_API_ID = 1003
STANDUP_API_ID = 1004
MOVE_API_ID = 1008


def normalize_angle_rad(angle: float) -> float:
    return math.atan2(math.sin(float(angle)), math.cos(float(angle)))


def clamp(value: float, low: float, high: float) -> float:
    return max(float(low), min(float(high), float(value)))


@dataclass(frozen=True, slots=True)
class PiperForwardServoConfig:
    stop_margin_m: float = 0.005
    far_distance_m: float = 0.18
    near_distance_m: float = 0.06
    far_speed_mps: float = 0.055
    mid_speed_mps: float = 0.040
    creep_speed_mps: float = 0.026
    wakeup_cmd_vx_mps: float = 0.036
    cruise_trim_vx_mps: float = -0.045
    overspeed_base_trim_mps: float = -0.055
    overspeed_gain: float = 1.15
    underspeed_gain: float = 0.60
    min_cmd_vx_mps: float = -0.105
    max_cmd_vx_mps: float = 0.045
    yaw_hold_gain: float = 1.80
    yaw_deadband_deg: float = 0.40
    visual_bearing_gain: float = 0.45
    max_visual_bearing_deg: float = 6.5
    max_yaw_rate_rps: float = 0.16


@dataclass(frozen=True, slots=True)
class PiperReverseServoConfig:
    stop_margin_m: float = 0.002
    far_retreat_m: float = 0.035
    desired_reverse_mps: float = -0.045
    gentle_reverse_mps: float = -0.028
    breakaway_cmd_vx_mps: float = -0.135
    steady_cmd_vx_mps: float = -0.115
    gentle_cmd_vx_mps: float = -0.085
    yaw_hold_gain: float = 2.20
    yaw_deadband_deg: float = 0.30
    max_yaw_rate_rps: float = 0.24


# 保留原默认配置类不变以 100% 兼容历史单测与回退；实机巡航段使用经过零偏阻尼限幅的提速预设，
# 终段 <=6cm 爬行速 (0.026 m/s) 与 5mm 提前到站裕量与基线完全一致，确保最终停靠精度不变。
FAST_PIPER_FORWARD_SERVO_CONFIG = PiperForwardServoConfig(
    far_speed_mps=0.092,
    mid_speed_mps=0.058,
    creep_speed_mps=0.026,
    wakeup_cmd_vx_mps=0.042,
    max_cmd_vx_mps=0.055,
)

FAST_FINAL_BLIND_FORWARD_SERVO_CONFIG = PiperForwardServoConfig(
    far_speed_mps=0.072,
    mid_speed_mps=0.048,
    creep_speed_mps=0.026,
    wakeup_cmd_vx_mps=0.038,
    max_cmd_vx_mps=0.048,
)

FAST_PIPER_REVERSE_SERVO_CONFIG = PiperReverseServoConfig(
    desired_reverse_mps=-0.075,
    gentle_reverse_mps=-0.028,
    breakaway_cmd_vx_mps=-0.145,
    steady_cmd_vx_mps=-0.125,
)


def active_piper_forward_servo_config(*, blind_final: bool = False) -> PiperForwardServoConfig:
    """返回当前生效的前向 50Hz 伺服参数（设置 GO2_CONSERVATIVE_CHASSIS_SPEED=1 可一键回退保守基线）。"""
    if os.environ.get("GO2_CONSERVATIVE_CHASSIS_SPEED", "0").strip() == "1":
        return PiperForwardServoConfig()
    return FAST_FINAL_BLIND_FORWARD_SERVO_CONFIG if blind_final else FAST_PIPER_FORWARD_SERVO_CONFIG


def active_piper_reverse_servo_config() -> PiperReverseServoConfig:
    """返回当前生效的后退 50Hz 伺服参数（设置 GO2_CONSERVATIVE_CHASSIS_SPEED=1 可一键回退保守基线）。"""
    if os.environ.get("GO2_CONSERVATIVE_CHASSIS_SPEED", "0").strip() == "1":
        return PiperReverseServoConfig()
    return FAST_PIPER_REVERSE_SERVO_CONFIG


def compute_projected_forward_m(
    anchor_xy: tuple[float, float],
    current_xy: tuple[float, float],
    reference_yaw_rad: float,
) -> float:
    """计算相对于参考锚点与参考航向的前向投影位移（正值为前进，负值为后退）。"""
    if not all(
        math.isfinite(v)
        for v in (anchor_xy[0], anchor_xy[1], current_xy[0], current_xy[1], reference_yaw_rad)
    ):
        return 0.0
    dx = float(current_xy[0]) - float(anchor_xy[0])
    dy = float(current_xy[1]) - float(anchor_xy[1])
    return math.cos(reference_yaw_rad) * dx + math.sin(reference_yaw_rad) * dy


def estimate_live_front_depth_m(
    camera_near_depth_m: float,
    anchor_xy: tuple[float, float],
    current_xy: tuple[float, float],
    anchor_yaw_rad: float,
) -> float:
    """在 2.3Hz 相机帧间隙利用 50Hz Sport 里程计实时估计当前目标前缘深度。"""
    delta_fwd = compute_projected_forward_m(anchor_xy, current_xy, anchor_yaw_rad)
    # 保守用于提前到站判断：只扣除真实正向推进量，避免里程计微小负抖动推迟停车
    return float(camera_near_depth_m) - max(0.0, delta_fwd)


def compute_piper_forward_servo(
    remaining_m: float,
    measured_vx_mps: float,
    sport_mode: int,
    current_yaw_rad: float,
    target_yaw_rad: float,
    *,
    visual_bearing_deg: float | None = None,
    config: PiperForwardServoConfig | None = None,
) -> tuple[float, float, float, bool]:
    """计算 50Hz 背臂零偏受控前向推进指令 ``(cmd_vx, cmd_wz, desired_vx, reached)``。"""
    cfg = config or PiperForwardServoConfig()
    if not all(math.isfinite(v) for v in (remaining_m, measured_vx_mps, current_yaw_rad, target_yaw_rad)):
        return 0.0, 0.0, 0.0, True

    if remaining_m <= cfg.stop_margin_m:
        return 0.0, 0.0, 0.0, True

    if remaining_m > cfg.far_distance_m:
        desired_vx = cfg.far_speed_mps
    elif remaining_m > cfg.near_distance_m:
        span = max(1e-4, cfg.far_distance_m - cfg.near_distance_m)
        ratio = (remaining_m - cfg.near_distance_m) / span
        desired_vx = cfg.mid_speed_mps + ratio * (cfg.far_speed_mps - cfg.mid_speed_mps)
    else:
        desired_vx = cfg.creep_speed_mps

    # 状态感知速度闭环：静站(mode!=3)先用温和正激励唤醒步态；一旦进入踏步态(mode==3)立即压制前倾零偏
    if int(sport_mode) != 3 and measured_vx_mps < 0.015:
        cmd_vx = cfg.wakeup_cmd_vx_mps
    else:
        v_err = desired_vx - measured_vx_mps
        if v_err >= 0.010:
            cmd_vx = clamp(0.022 + cfg.underspeed_gain * v_err, 0.018, cfg.max_cmd_vx_mps)
        elif v_err >= -0.010:
            cmd_vx = cfg.cruise_trim_vx_mps
        else:
            overspeed = measured_vx_mps - desired_vx
            cmd_vx = clamp(
                cfg.overspeed_base_trim_mps - cfg.overspeed_gain * overspeed,
                cfg.min_cmd_vx_mps,
                cfg.cruise_trim_vx_mps,
            )

    yaw_err = normalize_angle_rad(current_yaw_rad - target_yaw_rad)
    deadband_rad = math.radians(cfg.yaw_deadband_deg)
    wz_hold = 0.0
    if abs(yaw_err) > deadband_rad:
        eff_err = math.copysign(abs(yaw_err) - deadband_rad, yaw_err)
        wz_hold = -cfg.yaw_hold_gain * eff_err

    wz_vis = 0.0
    if (
        visual_bearing_deg is not None
        and math.isfinite(visual_bearing_deg)
        and abs(visual_bearing_deg) <= cfg.max_visual_bearing_deg
    ):
        # bearing > 0 表示目标偏右，需右转（wz < 0）
        wz_vis = -cfg.visual_bearing_gain * math.radians(visual_bearing_deg)

    cmd_wz = clamp(wz_hold + wz_vis, -cfg.max_yaw_rate_rps, cfg.max_yaw_rate_rps)
    return float(cmd_vx), float(cmd_wz), float(desired_vx), False


def compute_piper_reverse_servo(
    retreat_remaining_m: float,
    measured_vx_mps: float,
    current_yaw_rad: float,
    anchor_yaw_rad: float,
    *,
    config: PiperReverseServoConfig | None = None,
) -> tuple[float, float, bool]:
    """计算 50Hz 锁航向闭环直退指令 ``(cmd_vx, cmd_wz, reached)``，彻底消除倒车自发左拐。"""
    cfg = config or PiperReverseServoConfig()
    if not all(
        math.isfinite(v) for v in (retreat_remaining_m, measured_vx_mps, current_yaw_rad, anchor_yaw_rad)
    ):
        return 0.0, 0.0, True

    if retreat_remaining_m <= cfg.stop_margin_m:
        return 0.0, 0.0, True

    target_rev = cfg.desired_reverse_mps if retreat_remaining_m > cfg.far_retreat_m else cfg.gentle_reverse_mps
    if measured_vx_mps > -0.015:
        # 被背臂前倾零偏顶住尚未产生净后退 -> 给足破静摩擦负推力
        cmd_vx = cfg.breakaway_cmd_vx_mps
    elif measured_vx_mps < target_rev - 0.020:
        cmd_vx = cfg.gentle_cmd_vx_mps
    else:
        cmd_vx = cfg.steady_cmd_vx_mps

    yaw_err = normalize_angle_rad(current_yaw_rad - anchor_yaw_rad)
    deadband_rad = math.radians(cfg.yaw_deadband_deg)
    cmd_wz = 0.0
    if abs(yaw_err) > deadband_rad:
        eff_err = math.copysign(abs(yaw_err) - deadband_rad, yaw_err)
        cmd_wz = clamp(-cfg.yaw_hold_gain * eff_err, -cfg.max_yaw_rate_rps, cfg.max_yaw_rate_rps)

    return float(cmd_vx), float(cmd_wz), False


def clamp_piper_walk_speed(
    desired_vx_mps: float,
    measured_vx_mps: float | None,
    sport_mode: int | None = None,
    *,
    feedback_gain: float = 0.95,
    allow_negative_damping: bool = True,
    min_damping_vx_mps: float = -0.085,
) -> float:
    """通用前向速度闭环阻尼器（供地面物体视觉跟随与分段推进压制背臂超速前冲）。"""
    if not math.isfinite(desired_vx_mps) or desired_vx_mps <= 0.0:
        return 0.0
    if measured_vx_mps is None or not math.isfinite(measured_vx_mps):
        return float(desired_vx_mps)
    if sport_mode is not None and int(sport_mode) != 3 and measured_vx_mps < 0.015:
        return float(desired_vx_mps)
    excess = float(measured_vx_mps) - float(desired_vx_mps)
    if excess <= 0.008:
        return float(desired_vx_mps)
    adjusted = float(desired_vx_mps) - float(feedback_gain) * excess
    floor = float(min_damping_vx_mps) if allow_negative_damping else 0.0
    return clamp(adjusted, floor, float(desired_vx_mps))


def _extract_state_metrics(state: Any) -> tuple[int, int, int, float, float, float, float]:
    """返回 ``(mode, gait_type, error_code, vx, speed_hypot, abs_gyro_y, abs_gyro_z)``。"""
    mode = int(getattr(state, "mode", -1))
    gait_type = int(getattr(state, "gait_type", 0))
    error_code = int(getattr(state, "error_code", 0))
    vel = getattr(state, "velocity", ())
    vx = float(vel[0]) if len(vel) >= 1 else 0.0
    vy = float(vel[1]) if len(vel) >= 2 else 0.0
    speed = math.hypot(vx, vy)
    imu = getattr(state, "imu_state", None)
    gyro = getattr(imu, "gyroscope", ()) if imu is not None else ()
    abs_gy = abs(float(gyro[1])) if len(gyro) >= 2 else 0.0
    abs_gz = abs(float(gyro[2])) if len(gyro) >= 3 else abs(float(getattr(state, "yaw_speed", 0.0)))
    return mode, gait_type, error_code, vx, speed, abs_gy, abs_gz


def lock_legs_then_balance_stand(
    publish_api: Callable[[int, dict[str, float]], None],
    get_latest_state: Callable[[], tuple[Any | None, float]],
    wait_fn: Callable[[float], None],
    *,
    monotonic_fn: Callable[[], float] | None = None,
    allow_active_brake: bool = True,
    lock_hold_min_s: float = 0.22,
    lock_hold_max_s: float = 0.55,
    balance_timeout_s: float = 1.60,
) -> dict[str, Any]:
    """到站制动标准序列：短反推消速 -> STOPMOVE落地 -> StandUp(1004)锁腿停稳 -> BalanceStand(1002)静站。

    设计要点：
    - 若当前无新鲜反馈或处于趴卧/阻尼态（mode in (5, 7)），严禁发送 1004/1002 误拉起机器狗，仅发 STOPMOVE；
    - 若当前已是完全静止的 BalanceStand（mode==1, gait_type==0, speed<=0.025），仅补发 STOPMOVE 立即返回；
    - 刚从运动停下时，利用 mode=6 关节锁腿刚性吃掉背负机械臂惯性，消除顺应迈步前溜，停稳后立刻切回 mode=1。
    """
    import time as _time

    now_fn = monotonic_fn or _time.monotonic
    state, age_s = get_latest_state()

    # 1. 无状态反馈或处于趴卧/阻尼态：安全退化为纯 STOPMOVE
    if state is None or age_s > 0.8:
        for _ in range(5):
            publish_api(STOPMOVE_API_ID, {})
            wait_fn(0.04)
        return {"locked_mode6": False, "settled_in_lock": False, "final_mode": None, "stationary": False}

    mode, gait_type, err_code, vx, speed, abs_gy, abs_gz = _extract_state_metrics(state)
    if mode in (5, 7):
        for _ in range(3):
            publish_api(STOPMOVE_API_ID, {})
            wait_fn(0.04)
        return {"locked_mode6": False, "settled_in_lock": False, "final_mode": mode, "stationary": speed <= 0.03}

    # 已完全处于静止平衡站立，无需多切一次锁腿
    if mode == 1 and gait_type == 0 and speed <= 0.025 and abs_gz <= 0.05:
        for _ in range(3):
            publish_api(STOPMOVE_API_ID, {})
            wait_fn(0.03)
        return {"locked_mode6": False, "settled_in_lock": True, "final_mode": 1, "stationary": True}

    # 2. 若正在前向踏步冲刺，先做 60ms 主动反推点刹抽掉背臂前冲动量
    if allow_active_brake and mode == 3 and vx > 0.035:
        for _ in range(2):
            publish_api(MOVE_API_ID, {"x": -0.10, "y": 0.0, "z": 0.0})
            wait_fn(0.03)

    # 3. 连发 STOPMOVE 让摆动腿平稳着地（避免悬空直接锁腿产生冲击）
    touchdown_deadline = now_fn() + 0.35
    while now_fn() < touchdown_deadline:
        publish_api(STOPMOVE_API_ID, {})
        wait_fn(0.04)
        st, st_age = get_latest_state()
        if st is not None and st_age <= 0.6:
            m_cur, _, _, _, spd_cur, _, _ = _extract_state_metrics(st)
            if m_cur in (5, 7):
                return {"locked_mode6": False, "settled_in_lock": False, "final_mode": m_cur, "stationary": False}
            if m_cur == 1 or spd_cur <= 0.055:
                break

    # 4. 发送 StandUp (1004) 切入 mode=6 锁腿站立钉死原地，并等待余晃消散
    # 注：Go2 踏步态期间 sport.error_code 常为瞬态码 2（非故障），需允许 (0, 2) 切锁腿
    locked_mode6 = False
    settled_in_lock = False
    st, st_age = get_latest_state()
    if st is not None and st_age <= 0.6:
        m_cur, _, e_cur, _, _, _, _ = _extract_state_metrics(st)
        if m_cur not in (5, 7) and e_cur in (0, 2):
            for _ in range(3):
                publish_api(STANDUP_API_ID, {})
                wait_fn(0.04)
            lock_start = now_fn()
            calm_streak = 0
            while (now_fn() - lock_start) < lock_hold_max_s:
                wait_fn(0.04)
                st_lk, lk_age = get_latest_state()
                if st_lk is None or lk_age > 0.6:
                    break
                m_lk, _, _, _, spd_lk, gy_lk, gz_lk = _extract_state_metrics(st_lk)
                if m_lk == 6:
                    locked_mode6 = True
                if m_lk in (5, 7):
                    break
                if spd_lk <= 0.020 and gy_lk <= 0.08 and gz_lk <= 0.08:
                    calm_streak += 1
                    if (now_fn() - lock_start) >= lock_hold_min_s and calm_streak >= 2:
                        settled_in_lock = True
                        break
                else:
                    calm_streak = 0

    # 5. 余晃归零后立即切回 BalanceStand (1002) + STOPMOVE (1003)，确认 mode==1 静站
    bal_deadline = now_fn() + balance_timeout_s
    last_balance_sent = 0.0
    stationary_streak = 0
    final_mode = None
    while now_fn() < bal_deadline:
        now_t = now_fn()
        st_b, b_age = get_latest_state()
        if st_b is not None and b_age <= 0.6:
            m_b, g_b, _, _, spd_b, _, gz_b = _extract_state_metrics(st_b)
            final_mode = m_b
            if m_b in (5, 7):
                break
            if m_b != 1 and (now_t - last_balance_sent) >= 0.16:
                publish_api(BALANCESTAND_API_ID, {})
                last_balance_sent = now_t
            else:
                publish_api(STOPMOVE_API_ID, {})
            if m_b == 1 and g_b == 0 and spd_b <= 0.035 and gz_b <= 0.08:
                stationary_streak += 1
                if stationary_streak >= 2:
                    return {
                        "locked_mode6": locked_mode6,
                        "settled_in_lock": settled_in_lock,
                        "final_mode": 1,
                        "stationary": True,
                    }
            else:
                stationary_streak = 0
        else:
            publish_api(STOPMOVE_API_ID, {})
        wait_fn(0.04)

    # 兜底补发一次 BalanceStand + STOPMOVE，绝不把机器狗留在 mode=6 锁腿态
    if final_mode == 6:
        publish_api(BALANCESTAND_API_ID, {})
        wait_fn(0.08)
    publish_api(STOPMOVE_API_ID, {})
    st_end, end_age = get_latest_state()
    if st_end is not None and end_age <= 0.8:
        m_e, _, _, _, spd_e, _, _ = _extract_state_metrics(st_end)
        return {
            "locked_mode6": locked_mode6,
            "settled_in_lock": settled_in_lock,
            "final_mode": m_e,
            "stationary": (m_e == 1 and spd_e <= 0.04),
        }
    return {
        "locked_mode6": locked_mode6,
        "settled_in_lock": settled_in_lock,
        "final_mode": final_mode,
        "stationary": False,
    }
def soft_stop_to_balance_stand(
    publish_api: Callable[[int, dict[str, float]], None],
    get_latest_state: Callable[[], tuple[Any | None, float]],
    wait_fn: Callable[[float], None],
    *,
    monotonic_fn: Callable[[], float] | None = None,
    creep_watch_delay_s: float = 0.35,
    creep_vx_threshold_mps: float = 0.055,
    creep_speed_threshold_mps: float = 0.080,
    soft_timeout_s: float = 0.65,
) -> dict[str, Any]:
    """柔和停车（无 mode=6 抬头顿挫），内置前溜看门狗兜底。

    - 常规运动结束仅发 STOPMOVE(1003)（必要时轻补 BalanceStand 1002），自然回落至 mode=1 静站；
    - 严禁对趴卧/阻尼态（mode in (5, 7)）误拉起；
    - 若超过 creep_watch_delay_s 仍检测到前溜（vx > 0.055 m/s 或 speed > 0.08 m/s），
      或 soft_timeout_s 内未能确认静止，立即自动升级为 lock_legs_then_balance_stand 锁腿钉死。
    """
    import time as _time

    now_fn = monotonic_fn or _time.monotonic
    state, age_s = get_latest_state()

    if state is None or age_s > 0.8:
        for _ in range(5):
            publish_api(STOPMOVE_API_ID, {})
            wait_fn(0.04)
        return {
            "locked_mode6": False,
            "settled_in_lock": False,
            "escalated_to_lock": False,
            "final_mode": None,
            "stationary": False,
        }

    mode, gait_type, _, vx, speed, _, abs_gz = _extract_state_metrics(state)
    if mode in (5, 7):
        for _ in range(3):
            publish_api(STOPMOVE_API_ID, {})
            wait_fn(0.04)
        return {
            "locked_mode6": False,
            "settled_in_lock": False,
            "escalated_to_lock": False,
            "final_mode": mode,
            "stationary": speed <= 0.03,
        }

    if mode == 1 and gait_type == 0 and speed <= 0.025 and abs_gz <= 0.05:
        for _ in range(3):
            publish_api(STOPMOVE_API_ID, {})
            wait_fn(0.03)
        return {
            "locked_mode6": False,
            "settled_in_lock": False,
            "escalated_to_lock": False,
            "final_mode": 1,
            "stationary": True,
        }

    started = now_fn()
    last_balance_sent = 0.0
    calm_streak = 0
    last_vx = vx
    while (now_fn() - started) < soft_timeout_s:
        publish_api(STOPMOVE_API_ID, {})
        wait_fn(0.04)
        st, st_age = get_latest_state()
        if st is None or st_age > 0.6:
            continue
        m_cur, g_cur, _, vx_cur, spd_cur, _, gz_cur = _extract_state_metrics(st)
        last_vx = vx_cur
        if m_cur in (5, 7):
            return {
                "locked_mode6": False,
                "settled_in_lock": False,
                "escalated_to_lock": False,
                "final_mode": m_cur,
                "stationary": spd_cur <= 0.03,
            }
        if m_cur == 1 and g_cur == 0 and spd_cur <= 0.030 and gz_cur <= 0.08:
            calm_streak += 1
            if calm_streak >= 2:
                return {
                    "locked_mode6": False,
                    "settled_in_lock": False,
                    "escalated_to_lock": False,
                    "final_mode": 1,
                    "stationary": True,
                }
        else:
            calm_streak = 0

        now_t = now_fn()
        elapsed = now_t - started
        if elapsed >= creep_watch_delay_s and (
            vx_cur > creep_vx_threshold_mps or spd_cur > creep_speed_threshold_mps
        ):
            break
        if m_cur != 1 and elapsed >= 0.28 and spd_cur <= 0.045 and (now_t - last_balance_sent) >= 0.20:
            publish_api(BALANCESTAND_API_ID, {})
            last_balance_sent = now_t

    res = lock_legs_then_balance_stand(
        publish_api,
        get_latest_state,
        wait_fn,
        monotonic_fn=monotonic_fn,
        allow_active_brake=(last_vx > 0.045),
    )
    res["escalated_to_lock"] = True
    return res

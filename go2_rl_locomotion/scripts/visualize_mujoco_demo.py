#!/usr/bin/env python3
"""
Unitree Go2 + PiPER-L 复合机器人 MuJoCo 可视化与自操作演示脚本。

功能说明：
1. --mode interactive : 启动 MuJoCo 实时 3D 窗口，支持键盘实时遥控 (WASD/QE/空格急停)
                        或自动全工况巡检剧本，亲眼观察 23kg 背负状态下的步态、静站与转向。
2. --mode record      : 离屏渲染双视角 (跟踪侧斜视 + 跟踪高空俯视) 对比视频 .mp4、
                        六大工况关键帧拼图 .png 与 50Hz 全量物理遥测 .npz。
3. --only-telemetry   : 仅运行仿真并导出 50Hz 遥测 .npz，用于多版本策略 (v4/v8/v14) 对比画图。
"""

from __future__ import annotations

import argparse
import math
import select
import sys
import termios
import time
import tty
from dataclasses import dataclass
from pathlib import Path

import cv2
import imageio.v2 as imageio
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from go2_rl_lab.contract import raw_action_to_joint_targets  # noqa: E402
from scripts.eval_mujoco_gate1 import MuJoCoCompositeEvaluator  # noqa: E402

FONT_PATH = Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
FALLBACK_FONT_PATH = Path("/usr/share/fonts/truetype/droid/DroidSansFallbackFull.ttf")


@dataclass(frozen=True)
class ShowcaseStage:
    name: str
    label_cn: str
    duration_s: float
    vx: float
    vy: float
    wz: float


SHOWCASE_SCRIPT: tuple[ShowcaseStage, ...] = (
    ShowcaseStage("stand_init", "① 零速静站 (4s) — 零前溜/零踏步", 4.0, 0.0, 0.0, 0.0),
    ShowcaseStage("forward", "② 前进直行 (4.5s, vx=+0.4) — 对角小跑与直行抑偏航", 4.5, 0.4, 0.0, 0.0),
    ShowcaseStage("stand_brake", "③ 急停锁死静站 (3s, vx=0) — 刹停稳住不滑步", 3.0, 0.0, 0.0, 0.0),
    ShowcaseStage("reverse", "④ 倒车直行 (4s, vx=-0.3) — 负向稳走不左偏", 4.0, -0.3, 0.0, 0.0),
    ShowcaseStage("lateral", "⑤ 侧向横移 (3s, vy=+0.25) — 两侧平衡横行", 3.0, 0.0, 0.25, 0.0),
    ShowcaseStage("spin", "⑥ 原地转向 (3s, wz=+0.5) — 差速旋转抗高质心甩尾", 3.0, 0.0, 0.0, 0.5),
)

ABLATION_SCRIPT: tuple[ShowcaseStage, ...] = (
    ShowcaseStage("stand_10s", "零速静站 10s (检测漂移与原地踏步)", 10.0, 0.0, 0.0, 0.0),
    ShowcaseStage("forward_6s", "直行 6s (vx=+0.4, 检测左右偏航与后髋力矩)", 6.0, 0.4, 0.0, 0.0),
)


def quat_wxyz_to_euler_deg(q: np.ndarray) -> tuple[float, float, float]:
    """四元数 (w, x, y, z) 转 (roll, pitch, yaw) 角度制。"""
    w, x, y, z = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


def world_to_body_vel_xy(v_world_xy: np.ndarray, yaw_rad: float) -> np.ndarray:
    """将世界系 XY 速度投影到机身局部系 (前向vx, 左向vy)。"""
    cy = math.cos(yaw_rad)
    sy = math.sin(yaw_rad)
    vx_b = cy * float(v_world_xy[0]) + sy * float(v_world_xy[1])
    vy_b = -sy * float(v_world_xy[0]) + cy * float(v_world_xy[1])
    return np.array([vx_b, vy_b], dtype=np.float64)


def detect_foot_contacts(ev: MuJoCoCompositeEvaluator) -> np.ndarray:
    """返回长度4的布尔数组 [FR, FL, RR, RL]，表示各足端是否发生有效地面接触。"""
    contacts = np.zeros(4, dtype=bool)
    foot_id_to_idx = {gid: i for i, gid in enumerate(ev.foot_geom_ids)}
    for c_idx in range(ev.data.ncon):
        con = ev.data.contact[c_idx]
        if con.dist > 0.005:
            continue
        if con.geom1 in foot_id_to_idx and con.geom2 == 0:
            contacts[foot_id_to_idx[con.geom1]] = True
        elif con.geom2 in foot_id_to_idx and con.geom1 == 0:
            contacts[foot_id_to_idx[con.geom2]] = True
        elif con.geom1 in foot_id_to_idx and con.geom2 not in foot_id_to_idx:
            contacts[foot_id_to_idx[con.geom1]] = True
        elif con.geom2 in foot_id_to_idx and con.geom1 not in foot_id_to_idx:
            contacts[foot_id_to_idx[con.geom2]] = True
    return contacts


def get_script_command(script: tuple[ShowcaseStage, ...], t_sec: float) -> tuple[ShowcaseStage, float, float, float]:
    """根据当前仿真时间返回所在工况节点与 [vx, vy, wz]。"""
    elapsed = 0.0
    for st in script:
        if t_sec < elapsed + st.duration_s:
            return st, st.vx, st.vy, st.wz
        elapsed += st.duration_s
    last = script[-1]
    return last, last.vx, last.vy, last.wz


def load_hud_fonts() -> tuple[ImageFont.FreeTypeFont, ImageFont.FreeTypeFont]:
    """加载中文字体用于视频顶部状态栏渲染。"""
    if FONT_PATH.exists():
        try:
            # index=2 在 NotoSansCJK-Regular.ttc 中为 Simplified Chinese (SC)
            return ImageFont.truetype(str(FONT_PATH), 20, index=2), ImageFont.truetype(str(FONT_PATH), 17, index=2)
        except Exception:
            return ImageFont.truetype(str(FONT_PATH), 20), ImageFont.truetype(str(FONT_PATH), 17)
    if FALLBACK_FONT_PATH.exists():
        return ImageFont.truetype(str(FALLBACK_FONT_PATH), 20), ImageFont.truetype(str(FALLBACK_FONT_PATH), 17)
    default = ImageFont.load_default()
    return default, default


def draw_dual_frame(
    img_side: np.ndarray,
    img_top: np.ndarray,
    fonts: tuple[ImageFont.FreeTypeFont, ImageFont.FreeTypeFont],
    run_label: str,
    stage_label: str,
    t_sec: float,
    cmd: tuple[float, float, float],
    vel_body: tuple[float, float],
    yaw_deg: float,
    feet: np.ndarray,
    rear_front_ratio: float,
) -> np.ndarray:
    """将双视角 640x480 图像拼合为 1280x560 带中文遥测 HUD 的视频帧。"""
    h_img, w_img = img_side.shape[:2]
    hud_h = 80
    canvas = np.zeros((h_img + hud_h, w_img * 2, 3), dtype=np.uint8)
    canvas[:hud_h, :, :] = (24, 28, 36)
    canvas[hud_h:, :w_img, :] = img_side
    canvas[hud_h:, w_img:, :] = img_top

    # 中间分隔线
    canvas[hud_h:, w_img - 1 : w_img + 1, :] = (70, 80, 95)

    pil_img = Image.fromarray(canvas)
    draw = ImageDraw.Draw(pil_img)
    f_title, f_sub = fonts

    feet_str = "".join(
        f"{name}:{'●' if feet[i] else '○'} " for i, name in enumerate(("FR", "FL", "RR", "RL"))
    ).strip()
    line1 = f"Unitree Go2 + PiPER-L (23.0 kg) | 策略: {run_label} | {stage_label} | t = {t_sec:5.2f}s"
    line2 = (
        f"指令 [{cmd[0]:+.2f}, {cmd[1]:+.2f}, {cmd[2]:+.2f}] | "
        f"实测体速 vx={vel_body[0]:+.2f} vy={vel_body[1]:+.2f} m/s | "
        f"偏航={yaw_deg:+.2f}° | 触地 [{feet_str}] | 后/前力矩比={rear_front_ratio:.2f}"
    )
    draw.text((16, 10), line1, font=f_title, fill=(245, 248, 255))
    draw.text((16, 42), line2, font=f_sub, fill=(140, 225, 195))

    # 在两个视口左下角加相机说明标签
    draw.rectangle((10, hud_h + h_img - 32, 360, hud_h + h_img - 6), fill=(18, 22, 30))
    draw.text((18, hud_h + h_img - 29), "视角A：跟踪侧斜视 (观察四足步态与抬腿)", font=f_sub, fill=(255, 220, 130))
    draw.rectangle((w_img + 10, hud_h + h_img - 32, w_img + 370, hud_h + h_img - 6), fill=(18, 22, 30))
    draw.text((w_img + 18, hud_h + h_img - 29), "视角B：跟踪高空俯视 (观察走偏与直线度)", font=f_sub, fill=(130, 215, 255))

    return np.asarray(pil_img)


def save_keyframes_grid(keyframes: list[tuple[str, np.ndarray]], out_path: Path) -> None:
    """将录制过程中保存的关键帧拼成 3x2 总览长图，用于报告直接展示。"""
    if not keyframes:
        return
    cols = 2
    rows = math.ceil(len(keyframes) / cols)
    h, w = keyframes[0][1].shape[:2]
    # 缩放 0.65 倍减小文件体积且保留清晰度
    tw, th = int(w * 0.65), int(h * 0.65)
    pad = 12
    grid = np.full((rows * th + (rows + 1) * pad, cols * tw + (cols + 1) * pad, 3), 18, dtype=np.uint8)
    for idx, (_name, frame) in enumerate(keyframes):
        r = idx // cols
        c = idx % cols
        resized = cv2.resize(frame, (tw, th), interpolation=cv2.INTER_AREA)
        y0 = pad + r * (th + pad)
        x0 = pad + c * (tw + pad)
        grid[y0 : y0 + th, x0 : x0 + tw] = resized
    out_path.parent.mkdir(parents=True, exist_ok=True)
    imageio.imwrite(str(out_path), grid)


def run_record_or_telemetry(
    run_dir: Path,
    script: tuple[ShowcaseStage, ...],
    out_npz: Path,
    out_mp4: Path | None = None,
    out_keyframes: Path | None = None,
    fps: int = 25,
) -> dict:
    """运行脚本剧本，导出 50Hz 遥测数组，可选录制双视角 MP4 与关键帧拼图。"""
    scene_xml = REPO_ROOT / "assets/mjcf/scene_composite.xml"
    onnx_path = run_dir / "policy.onnx"
    deploy_yaml = run_dir / "deploy.yaml"
    ev = MuJoCoCompositeEvaluator(scene_xml, onnx_path=onnx_path, deploy_yaml=deploy_yaml)

    obs_hist, prev_act, prev_q_des = ev.reset_standing()
    input_name = ev.session.get_inputs()[0].name
    dt_policy = 0.02  # 50 Hz
    total_dur = sum(st.duration_s for st in script)
    total_steps = int(round(total_dur / dt_policy))
    render_stride = max(1, int(round(50 / fps)))

    # 数据缓存
    t_arr, cmd_arr, pos_arr, euler_arr = [], [], [], []
    vel_world_arr, vel_body_arr, feet_arr = [], [], []
    q_arr, q_des_arr, qvel_arr, tau_arr, act_arr, power_arr = [], [], [], [], [], []
    stage_idx_arr = []

    stage_bounds: list[tuple[float, float, str]] = []
    acc_t = 0.0
    for st in script:
        stage_bounds.append((acc_t, acc_t + st.duration_s, st.name))
        acc_t += st.duration_s

    keyframe_targets: dict[str, float] = {}
    for s0, s1, sname in stage_bounds:
        # 抓取每个阶段中后段最具代表性的时刻（避开刚切换瞬态）
        keyframe_targets[sname] = s0 + 0.65 * (s1 - s0)
    captured_keyframes: dict[str, np.ndarray] = {}

    writer = None
    renderer = None
    cam_side = None
    cam_top = None
    fonts = None
    if out_mp4 is not None:
        out_mp4.parent.mkdir(parents=True, exist_ok=True)
        writer = imageio.get_writer(str(out_mp4), fps=fps, codec="libx264", quality=7, macro_block_size=8)
        renderer = mujoco.Renderer(ev.model, height=480, width=640)
        cam_side = mujoco.MjvCamera()
        cam_side.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        cam_side.trackbodyid = ev.base_body_id
        cam_side.distance = 1.48
        cam_side.azimuth = 135.0
        cam_side.elevation = -18.0

        cam_top = mujoco.MjvCamera()
        cam_top.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        cam_top.trackbodyid = ev.base_body_id
        cam_top.distance = 2.10
        cam_top.azimuth = 90.0
        cam_top.elevation = -78.0
        fonts = load_hud_fonts()

    try:
        for step in range(total_steps):
            t_sec = step * dt_policy
            st, vx, vy, wz = get_script_command(script, t_sec)
            s_idx = script.index(st)

            frame_53 = ev._read_obs_frame_53(vx, vy, wz, prev_act)
            obs_hist.push(frame_53)
            raw_act = ev.session.run(
                None, {input_name: np.asarray(obs_hist.get_stacked(), dtype=np.float32).reshape(1, -1)}
            )[0][0]
            clipped_act, q_des_sdk12 = raw_action_to_joint_targets(
                raw_act, prev_q_des_12=prev_q_des, max_step_rad=0.35
            )
            prev_act = clipped_act
            prev_q_des = q_des_sdk12

            # 500Hz 子步 PD 控制 (每个 20ms 策略周期走 10 个 2ms 物理步)
            tau_accum = np.zeros(12, dtype=np.float64)
            pow_accum = np.zeros(12, dtype=np.float64)
            for _ in range(ev.substeps_per_policy):
                ev._apply_pd_and_step(q_des_sdk12.astype(np.float64))
                tau_sub = ev.data.ctrl[ev.leg_act_ids].copy()
                qvel_sub = ev.data.qvel[ev.leg_qvel_ids].copy()
                tau_accum += tau_sub
                pow_accum += np.maximum(0.0, tau_sub * qvel_sub)
            tau_mean = tau_accum / ev.substeps_per_policy
            pow_mean = pow_accum / ev.substeps_per_policy

            pos = ev.data.qpos[0:3].copy()
            quat = ev.data.qpos[3:7].copy()
            roll_d, pitch_d, yaw_d = quat_wxyz_to_euler_deg(quat)
            vel_w = ev.data.qvel[0:3].copy()
            vel_b = world_to_body_vel_xy(vel_w[:2], math.radians(yaw_d))
            feet = detect_foot_contacts(ev)

            t_arr.append(t_sec)
            cmd_arr.append([vx, vy, wz])
            pos_arr.append(pos)
            euler_arr.append([roll_d, pitch_d, yaw_d])
            vel_world_arr.append(vel_w)
            vel_body_arr.append(vel_b)
            feet_arr.append(feet)
            q_arr.append(ev.data.qpos[ev.leg_qpos_ids].copy())
            q_des_arr.append(q_des_sdk12.copy())
            qvel_arr.append(ev.data.qvel[ev.leg_qvel_ids].copy())
            tau_arr.append(tau_mean)
            power_arr.append(pow_mean)
            act_arr.append(clipped_act.copy())
            stage_idx_arr.append(s_idx)

            if writer is not None and renderer is not None and (step % render_stride == 0):
                front_rms = float(np.sqrt(np.mean(tau_mean[:6] ** 2))) + 1e-6
                rear_rms = float(np.sqrt(np.mean(tau_mean[6:] ** 2)))
                renderer.update_scene(ev.data, camera=cam_side)
                img_side = renderer.render().copy()
                renderer.update_scene(ev.data, camera=cam_top)
                img_top = renderer.render().copy()
                frame_rgb = draw_dual_frame(
                    img_side=img_side,
                    img_top=img_top,
                    fonts=fonts,
                    run_label=run_dir.name,
                    stage_label=st.label_cn,
                    t_sec=t_sec,
                    cmd=(vx, vy, wz),
                    vel_body=(float(vel_b[0]), float(vel_b[1])),
                    yaw_deg=yaw_d,
                    feet=feet,
                    rear_front_ratio=rear_rms / front_rms,
                )
                writer.append_data(frame_rgb)
                # 捕获每个阶段的代表关键帧
                for sname, target_t in keyframe_targets.items():
                    if sname not in captured_keyframes and abs(t_sec - target_t) <= (render_stride * dt_policy + 1e-3):
                        captured_keyframes[sname] = frame_rgb.copy()
    finally:
        if writer is not None:
            writer.close()
        if renderer is not None:
            renderer.close()

    out_npz.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(
        str(out_npz),
        t=np.asarray(t_arr, dtype=np.float64),
        cmd=np.asarray(cmd_arr, dtype=np.float64),
        pos=np.asarray(pos_arr, dtype=np.float64),
        euler_deg=np.asarray(euler_arr, dtype=np.float64),
        vel_world=np.asarray(vel_world_arr, dtype=np.float64),
        vel_body=np.asarray(vel_body_arr, dtype=np.float64),
        feet=np.asarray(feet_arr, dtype=bool),
        q=np.asarray(q_arr, dtype=np.float64),
        q_des=np.asarray(q_des_arr, dtype=np.float64),
        qvel=np.asarray(qvel_arr, dtype=np.float64),
        tau=np.asarray(tau_arr, dtype=np.float64),
        power=np.asarray(power_arr, dtype=np.float64),
        act=np.asarray(act_arr, dtype=np.float64),
        stage_idx=np.asarray(stage_idx_arr, dtype=np.int32),
        stage_names=np.asarray([st.name for st in script]),
        stage_bounds=np.asarray([[s0, s1] for s0, s1, _ in stage_bounds], dtype=np.float64),
    )

    if out_keyframes is not None and captured_keyframes:
        ordered = [(st.name, captured_keyframes[st.name]) for st in script if st.name in captured_keyframes]
        save_keyframes_grid(ordered, out_keyframes)

    pos_np = np.asarray(pos_arr)
    euler_np = np.asarray(euler_arr)
    return {
        "run_name": run_dir.name,
        "duration_s": float(total_dur),
        "final_pos_xy": [float(pos_np[-1, 0]), float(pos_np[-1, 1])],
        "final_yaw_deg": float(euler_np[-1, 2]),
        "npz": str(out_npz),
        "mp4": str(out_mp4) if out_mp4 else None,
        "keyframes": str(out_keyframes) if out_keyframes else None,
    }


def run_interactive(
    run_dir: Path,
    init_vx: float = 0.0,
    init_vy: float = 0.0,
    init_wz: float = 0.0,
    auto_script: bool = False,
    max_seconds: float | None = None,
) -> None:
    """启动 MuJoCo 被动实时 3D 窗口，支持终端键盘按键交互遥控。"""
    import mujoco.viewer

    scene_xml = REPO_ROOT / "assets/mjcf/scene_composite.xml"
    ev = MuJoCoCompositeEvaluator(
        scene_xml,
        onnx_path=run_dir / "policy.onnx",
        deploy_yaml=run_dir / "deploy.yaml",
    )
    obs_hist, prev_act, prev_q_des = ev.reset_standing()
    input_name = ev.session.get_inputs()[0].name

    vx, vy, wz = float(init_vx), float(init_vy), float(init_wz)
    use_script = bool(auto_script)
    dt_policy = 0.02

    print("\n" + "=" * 72)
    print(f"MuJoCo 实时交互窗口已启动 | 模型: {run_dir.name}")
    print("终端快捷键说明 (请在当前终端窗口直接按键，无需回车):")
    print("  [W / S] 前进/后退速度 +/- 0.10 m/s    [A / D] 左右横移速度 +/- 0.10 m/s")
    print("  [Q / E] 原地逆/顺时针旋转 +/- 0.15 rad/s [空格]  急停归零 (测试零前溜/零踏步)")
    print("  [P]     切换 自动全工况巡检剧本 / 手动遥控  [R] 重置站姿与原点   [X] 退出")
    print("=" * 72 + "\n")

    stdin_fd = sys.stdin.fileno() if sys.stdin.isatty() else None
    old_term = termios.tcgetattr(stdin_fd) if stdin_fd is not None else None
    try:
        if stdin_fd is not None:
            tty.setcbreak(stdin_fd)

        with mujoco.viewer.launch_passive(ev.model, ev.data) as viewer:
            # 设置默认跟随视角
            viewer.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
            viewer.cam.trackbodyid = ev.base_body_id
            viewer.cam.distance = 1.6
            viewer.cam.azimuth = 135.0
            viewer.cam.elevation = -20.0

            sim_t = 0.0
            wall_start = time.monotonic()
            step_cnt = 0

            while viewer.is_running():
                if max_seconds is not None and (time.monotonic() - wall_start) >= max_seconds:
                    break

                # 非阻塞读取终端键盘
                if stdin_fd is not None and select.select([sys.stdin], [], [], 0.0)[0]:
                    ch = sys.stdin.read(1).lower()
                    if ch == "x":
                        break
                    elif ch == "r":
                        obs_hist, prev_act, prev_q_des = ev.reset_standing()
                        sim_t = 0.0
                    elif ch == "p":
                        use_script = not use_script
                    elif ch == " ":
                        use_script = False
                        vx, vy, wz = 0.0, 0.0, 0.0
                    elif ch == "w":
                        use_script = False
                        vx = min(0.8, round(vx + 0.1, 2))
                    elif ch == "s":
                        use_script = False
                        vx = max(-0.5, round(vx - 0.1, 2))
                    elif ch == "a":
                        use_script = False
                        vy = min(0.4, round(vy + 0.1, 2))
                    elif ch == "d":
                        use_script = False
                        vy = max(-0.4, round(vy - 0.1, 2))
                    elif ch == "q":
                        use_script = False
                        wz = min(1.0, round(wz + 0.15, 2))
                    elif ch == "e":
                        use_script = False
                        wz = max(-1.0, round(wz - 0.15, 2))

                if use_script:
                    loop_t = sim_t % sum(s.duration_s for s in SHOWCASE_SCRIPT)
                    st, vx, vy, wz = get_script_command(SHOWCASE_SCRIPT, loop_t)
                    mode_tag = f"剧本:{st.name}"
                else:
                    mode_tag = "手动遥控"

                step_t0 = time.monotonic()
                frame_53 = ev._read_obs_frame_53(vx, vy, wz, prev_act)
                obs_hist.push(frame_53)
                raw_act = ev.session.run(
                    None, {input_name: np.asarray(obs_hist.get_stacked(), dtype=np.float32).reshape(1, -1)}
                )[0][0]
                clipped_act, q_des_sdk12 = raw_action_to_joint_targets(
                    raw_act, prev_q_des_12=prev_q_des, max_step_rad=0.35
                )
                prev_act = clipped_act
                prev_q_des = q_des_sdk12

                for _ in range(ev.substeps_per_policy):
                    ev._apply_pd_and_step(q_des_sdk12.astype(np.float64))
                viewer.sync()

                sim_t += dt_policy
                step_cnt += 1

                if step_cnt % 10 == 0:
                    pos = ev.data.xpos[ev.base_body_id]
                    quat = ev.data.xquat[ev.base_body_id]
                    _, _, yaw_d = quat_wxyz_to_euler_deg(quat)
                    vel_w = ev.data.qvel[0:3]
                    vel_b = world_to_body_vel_xy(vel_w[:2], math.radians(yaw_d))
                    tau = ev.data.ctrl[ev.leg_act_ids]
                    f_rms = float(np.sqrt(np.mean(tau[:6] ** 2))) + 1e-6
                    r_rms = float(np.sqrt(np.mean(tau[6:] ** 2)))
                    feet = detect_foot_contacts(ev)
                    print(
                        f"\r[{mode_tag}] cmd=({vx:+.2f},{vy:+.2f},{wz:+.2f}) | "
                        f"v_body=({vel_b[0]:+.2f},{vel_b[1]:+.2f}) | "
                        f"xy=({pos[0]:+.2f},{pos[1]:+.2f}) yaw={yaw_d:+.1f}° | "
                        f"触地脚={int(feet.sum())}/4 | 后/前力矩比={r_rms/f_rms:.2f}   ",
                        end="",
                        flush=True,
                    )

                remain = dt_policy - (time.monotonic() - step_t0)
                if remain > 0:
                    time.sleep(remain)
    finally:
        if old_term is not None and stdin_fd is not None:
            termios.tcsetattr(stdin_fd, termios.TCSADRAIN, old_term)
        print("\n已安全关闭 MuJoCo 交互演示窗口。")


def main() -> None:
    parser = argparse.ArgumentParser(description="Unitree Go2 + PiPER-L MuJoCo 可视化演示工具")
    parser.add_argument(
        "--mode",
        choices=("interactive", "record", "telemetry", "ablation"),
        default="interactive",
        help="interactive=打开3D实时操作窗口; record=录制双视角视频+关键帧+遥测; telemetry=仅导出遥测; ablation=导出v4/v8/v14对比遥测",
    )
    parser.add_argument(
        "--run-dir",
        type=Path,
        default=REPO_ROOT / "exported/phase1_v14_level",
        help="包含 policy.onnx 与 deploy.yaml 的模型目录",
    )
    parser.add_argument("--vx", type=float, default=0.0, help="interactive 模式初始前向速度")
    parser.add_argument("--vy", type=float, default=0.0, help="interactive 模式初始横移速度")
    parser.add_argument("--wz", type=float, default=0.0, help="interactive 模式初始转向角速度")
    parser.add_argument("--auto-script", action="store_true", help="interactive 模式下直接循环自动巡检剧本")
    parser.add_argument("--max-seconds", type=float, default=None, help="interactive 模式自动退出秒数 (可选)")
    parser.add_argument("--fps", type=int, default=25, help="record 模式视频帧率")
    args = parser.parse_args()

    vis_dir = REPO_ROOT / "visualizations"

    if args.mode == "interactive":
        run_interactive(
            run_dir=args.run_dir,
            init_vx=args.vx,
            init_vy=args.vy,
            init_wz=args.wz,
            auto_script=args.auto_script,
            max_seconds=args.max_seconds,
        )
    elif args.mode == "record":
        summary = run_record_or_telemetry(
            run_dir=args.run_dir,
            script=SHOWCASE_SCRIPT,
            out_npz=vis_dir / f"{args.run_dir.name}_showcase_telemetry.npz",
            out_mp4=vis_dir / f"{args.run_dir.name}_showcase.mp4",
            out_keyframes=vis_dir / f"{args.run_dir.name}_keyframes.png",
            fps=args.fps,
        )
        print(summary)
    elif args.mode == "telemetry":
        summary = run_record_or_telemetry(
            run_dir=args.run_dir,
            script=SHOWCASE_SCRIPT,
            out_npz=vis_dir / f"{args.run_dir.name}_showcase_telemetry.npz",
        )
        print(summary)
    elif args.mode == "ablation":
        for name in ("phase1_v4", "phase1_v8_polish", "phase1_v14_level"):
            rdir = REPO_ROOT / "exported" / name
            if not (rdir / "policy.onnx").exists():
                print(f"[SKIP] {rdir} 不存在 policy.onnx")
                continue
            s_stand = run_record_or_telemetry(
                run_dir=rdir,
                script=(ABLATION_SCRIPT[0],),
                out_npz=vis_dir / f"ablation_{name}_stand.npz",
            )
            s_fwd = run_record_or_telemetry(
                run_dir=rdir,
                script=(ABLATION_SCRIPT[1],),
                out_npz=vis_dir / f"ablation_{name}_fwd.npz",
            )
            print("STAND:", s_stand)
            print("FWD  :", s_fwd)


if __name__ == "__main__":
    main()

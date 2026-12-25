#!/usr/bin/env python3
"""
Gate 1 训练演进与 MuJoCo 物理表现可视化诊断图生成器。

从真实的 TensorBoard tfevents 日志与 visualize_mujoco_demo.py 录得的 .npz 遥测中读取数据，
生成 4 张高分辨率中文诊断图：
  1. 01_training_evolution_v1_to_v14.png : v1~v14 迭代训练曲线与关键调参拐点
  2. 02_symmetry_and_baseline_ablation.png : v4 vs v8(未对称) vs v14(对称终版) 同台对比
  3. 03_gait_and_posture_timeseries.png   : 21.5s 全工况巡检速度跟踪、四足步态时序与姿态曲线
  4. 04_rear_hip_cooling_and_torque_profile.png : 12 关节力矩分布、后/前负载比与机械功耗诊断
"""

from __future__ import annotations

import argparse
import shutil
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.font_manager as fm
import matplotlib.pyplot as plt
import numpy as np
from tensorboard.backend.event_processing.event_accumulator import EventAccumulator

REPO_ROOT = Path(__file__).resolve().parents[1]
FONT_PATH = Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
FALLBACK_FONT_PATH = Path("/usr/share/fonts/truetype/droid/DroidSansFallbackFull.ttf")

JOINT_NAMES_12 = (
    "FR_hip", "FR_thigh", "FR_calf",
    "FL_hip", "FL_thigh", "FL_calf",
    "RR_hip", "RR_thigh", "RR_calf",
    "RL_hip", "RL_thigh", "RL_calf",
)


def setup_chinese_font() -> None:
    """配置 matplotlib 中英混排字体，确保中文、ASCII 字母、数字与符号全覆盖无方块。"""
    if FONT_PATH.exists():
        fm.fontManager.addfont(str(FONT_PATH))
        prop = fm.FontProperties(fname=str(FONT_PATH))
        plt.rcParams["font.sans-serif"] = [prop.get_name(), "DejaVu Sans"]
    elif FALLBACK_FONT_PATH.exists():
        fm.fontManager.addfont(str(FALLBACK_FONT_PATH))
        prop = fm.FontProperties(fname=str(FALLBACK_FONT_PATH))
        plt.rcParams["font.sans-serif"] = ["DejaVu Sans", prop.get_name()]
    plt.rcParams["axes.unicode_minus"] = False


def load_tb_run_scalars(run_dir: Path, tags: list[str]) -> dict[str, tuple[np.ndarray, np.ndarray]]:
    """读取单个日志目录中指定 tag 的 (steps, values)。"""
    ea = EventAccumulator(str(run_dir), size_guidance={"scalars": 0})
    ea.Reload()
    avail = set(ea.Tags().get("scalars", []))
    out: dict[str, tuple[np.ndarray, np.ndarray]] = {}
    for tag in tags:
        if tag not in avail:
            continue
        events = ea.Scalars(tag)
        if not events:
            continue
        steps = np.array([e.step for e in events], dtype=np.float64)
        vals = np.array([e.value for e in events], dtype=np.float64)
        out[tag] = (steps, vals)
    return out


def plot_training_evolution(logs_root: Path, out_path: Path) -> None:
    """图 1: 绘制 v1 -> v14 训练迭代全过程演化。"""
    # 按历史时间顺序选取关键里程碑版本
    milestone_specs = [
        ("2026-12-14_17-52-30_phase1_v1", "v1\n早摔", "#d62728"),
        ("2026-12-14_18-04-04_phase1_v2", "v2\n死站", "#ff7f0e"),
        ("2026-12-14_18-44-20_phase1_v4", "v4\n擦地", "#9467bd"),
        ("2026-12-14_19-46-40_phase1_v6", "v6\nKp40破冰", "#8c564b"),
        ("2026-12-15_09-46-45_phase1_v7_cont", "v7_cont\n平稳对角", "#17becf"),
        ("2026-12-15_10-32-06_phase1_v8_polish", "v8\n降噪抛光", "#e377c2"),
        ("2026-12-15_11-10-38_phase1_v9_sym", "v9\n对称消偏航", "#2ca02c"),
        ("2026-12-15_11-32-48_phase1_v10_final", "v10\n零速锁死", "#bcbd22"),
        ("2026-12-15_12-07-53_phase1_v12_gate1pass", "v12\n达标", "#1f77b4"),
        ("2026-12-15_14-13-11_phase1_v14_level", "v14\n最终终版", "#0b5394"),
    ]
    tags = [
        "Train/mean_reward",
        "Episode_Termination/time_out",
        "Metrics/base_velocity/error_vel_xy",
        "Metrics/base_velocity/error_vel_yaw",
        "Loss/symmetry",
        "Episode_Reward/gated_trot_sync",
        "Episode_Reward/action_rate_l2",
        "Episode_Reward/stand_still_anti_step",
    ]

    segments = []
    cum_offset = 0.0
    for dirname, label, color in milestone_specs:
        rdir = logs_root / dirname
        if not rdir.exists():
            continue
        data = load_tb_run_scalars(rdir, tags)
        if not data:
            continue
        # 确定本段 step 跨度（优先看 Train/mean_reward）
        ref_tag = "Train/mean_reward" if "Train/mean_reward" in data else next(iter(data))
        ref_steps = data[ref_tag][0]
        local_steps_norm = ref_steps - ref_steps[0]
        span = max(float(local_steps_norm[-1]), 1.0)
        segments.append({
            "label": label,
            "color": color,
            "offset": cum_offset,
            "span": span,
            "raw_start": float(ref_steps[0]),
            "data": data,
        })
        cum_offset += span + 40.0  # 段间留出 40 步视觉间距

    fig, axes = plt.subplots(2, 2, figsize=(16, 10), dpi=160, sharex=True)
    ax1, ax2, ax3, ax4 = axes.ravel()
    ax1_r = ax1.twinx()

    def draw_seg_line(ax, seg, tag, **kwargs):
        if tag not in seg["data"]:
            return
        st, val = seg["data"][tag]
        x = seg["offset"] + (st - seg["raw_start"])
        ax.plot(x, val, **kwargs)

    for idx, seg in enumerate(segments):
        x0, x1 = seg["offset"], seg["offset"] + seg["span"]
        for ax in (ax1, ax2, ax3, ax4):
            ax.axvspan(x0, x1, color=seg["color"], alpha=0.05)
            if idx > 0:
                ax.axvline(x0 - 20.0, color="#aaaaaa", linestyle=":", linewidth=0.9)

        # 子图1: 总奖励 & 存活率
        draw_seg_line(ax1, seg, "Train/mean_reward", color=seg["color"], linewidth=1.8, label=seg["label"].replace("\n", " "))
        draw_seg_line(ax1_r, seg, "Episode_Termination/time_out", color="#333333", linestyle="--", linewidth=1.3, alpha=0.8)

        # 子图2: 速度与偏航跟踪误差
        draw_seg_line(ax2, seg, "Metrics/base_velocity/error_vel_xy", color="#1f77b4", linewidth=1.6, label="线速度误差 error_vel_xy" if idx == len(segments) - 1 else None)
        draw_seg_line(ax2, seg, "Metrics/base_velocity/error_vel_yaw", color="#d62728", linewidth=1.4, linestyle="-.", label="偏航误差 error_vel_yaw" if idx == len(segments) - 1 else None)

        # 子图3: 对称损失与对角步态同步
        draw_seg_line(ax3, seg, "Loss/symmetry", color="#2ca02c", linewidth=1.8, label="左右镜像对称 Loss" if idx == len(segments) - 1 else None)
        draw_seg_line(ax3, seg, "Episode_Reward/gated_trot_sync", color="#ff7f0e", linewidth=1.5, label="对角 Trot 同步奖励" if idx == len(segments) - 1 else None)

        # 子图4: 动作变化率惩罚与静站防踏步惩罚
        draw_seg_line(ax4, seg, "Episode_Reward/action_rate_l2", color="#9467bd", linewidth=1.6, label="动作变化率 action_rate_l2" if idx == len(segments) - 1 else None)
        draw_seg_line(ax4, seg, "Episode_Reward/stand_still_anti_step", color="#8c564b", linewidth=1.5, label="静站防滑/踏步惩罚" if idx == len(segments) - 1 else None)

        # 在顶部标注版本标签（奇偶错落两行高度避免拥挤）
        y_lbl = 1.01 if (idx % 2 == 0) else 1.09
        ax1.text(
            0.5 * (x0 + x1),
            y_lbl,
            seg["label"],
            transform=ax1.get_xaxis_transform(),
            ha="center",
            va="bottom",
            fontsize=8.3,
            color=seg["color"],
            fontweight="bold",
        )

    ax1.set_title("A. 存活完成率 (虚线) 与总回报演进（注：随版本新增惩罚项，奖励基线动态调整）", fontsize=11, pad=54, fontweight="bold")
    ax1.set_ylabel("平均回合奖励 Mean Reward")
    ax1_r.set_ylabel("超时正常结束率 time_out (1.0=不摔机)")
    ax1_r.set_ylim(-0.05, 1.12)
    ax1.grid(True, alpha=0.25)

    ax2.set_title("B. 速度跟踪与抗偏航误差收敛轨迹", fontsize=11, fontweight="bold")
    ax2.set_ylabel("跟踪误差 (m/s 或 rad/s)")
    ax2.legend(loc="upper right", fontsize=9)
    ax2.grid(True, alpha=0.25)

    ax3.set_title("C. 左右镜像对称性 (v9 引入) 与对角步态同步性", fontsize=11, fontweight="bold")
    ax3.set_ylabel("数值")
    ax3.set_xlabel("串联迭代步数（每段之间为各版本调参切换点）")
    ax3.legend(loc="upper right", fontsize=9)
    ax3.grid(True, alpha=0.25)

    ax4.set_title("D. 动作平滑约束与零速静站惩罚收敛", fontsize=11, fontweight="bold")
    ax4.set_ylabel("惩罚项回合贡献")
    ax4.set_xlabel("串联迭代步数（每段之间为各版本调参切换点）")
    ax4.legend(loc="lower right", fontsize=9)
    ax4.grid(True, alpha=0.25)

    fig.suptitle("Unitree Go2 + PiPER-L (23kg) Phase 1 训练全历程复盘 (v1 → v14 真实 TensorBoard 数据)", fontsize=14, fontweight="bold", y=0.995)
    fig.tight_layout(rect=[0, 0, 1, 0.96])
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(str(out_path), dpi=160)
    plt.close(fig)


def plot_ablation_comparison(vis_dir: Path, out_path: Path) -> None:
    """图 2: MuJoCo 实测对比 v4(擦地) vs v8(未对称偏航19°) vs v14(终版)."""
    versions = [
        ("phase1_v4", "v4 早期擦地版 (Kp25/无对称)", "#9467bd", "--"),
        ("phase1_v8_polish", "v8 未加左右对称版 (左偏19.1°)", "#e6550d", "-."),
        ("phase1_v14_level", "v14 最终对称平滑版 (Gate1终版)", "#0b5394", "-"),
    ]
    fig, axes = plt.subplots(2, 2, figsize=(15, 10), dpi=160)
    ax_xy, ax_yaw, ax_stand, ax_bar = axes.ravel()

    bar_labels = []
    yaw_per_m_vals = []
    act_rate_vals = []
    rf_ratio_vals = []
    stand_drift_cm_vals = []
    colors = []

    for vname, label, col, ls in versions:
        fwd_p = vis_dir / f"ablation_{vname}_fwd.npz"
        std_p = vis_dir / f"ablation_{vname}_stand.npz"
        if not fwd_p.exists() or not std_p.exists():
            continue
        fwd = np.load(fwd_p)
        std = np.load(std_p)

        # A: XY 轨迹
        pos_f = fwd["pos"]
        ax_xy.plot(pos_f[:, 0], pos_f[:, 1], color=col, linestyle=ls, linewidth=2.4, label=label)
        ax_xy.scatter([pos_f[-1, 0]], [pos_f[-1, 1]], color=col, s=55, zorder=5)

        # B: 偏航角随时间漂移
        t_f = fwd["t"]
        yaw_f = fwd["euler_deg"][:, 2]
        ax_yaw.plot(t_f, yaw_f, color=col, linestyle=ls, linewidth=2.2, label=f"{vname}: 终值 {yaw_f[-1]:+.2f}°")

        # C: 10s 静站漂移曲线 (cm)
        t_s = std["t"]
        pos_s = std["pos"]
        drift_cm = np.linalg.norm(pos_s[:, :2] - pos_s[0, :2], axis=1) * 100.0
        air_ticks = int(np.sum(np.sum(std["feet"], axis=1) < 4))
        ax_stand.plot(t_s, drift_cm, color=col, linestyle=ls, linewidth=2.2, label=f"{vname}: 最大 {drift_cm.max():.2f}cm | 抬脚 {air_ticks} 帧")

        # 统计指标
        dist = float(np.linalg.norm(pos_f[-1, :2] - pos_f[0, :2]))
        yaw_end = abs(float(yaw_f[-1]))
        yaw_per_m = yaw_end / max(dist, 0.25)
        act_diff = np.diff(fwd["act"], axis=0)
        act_rate = float(np.mean(np.sqrt(np.mean(act_diff ** 2, axis=1))))
        tau_f = fwd["tau"]
        f_rms = float(np.sqrt(np.mean(tau_f[:, :6] ** 2))) + 1e-6
        r_rms = float(np.sqrt(np.mean(tau_f[:, 6:] ** 2)))

        bar_labels.append(vname.replace("phase1_", ""))
        yaw_per_m_vals.append(yaw_per_m)
        act_rate_vals.append(act_rate)
        rf_ratio_vals.append(r_rms / f_rms)
        stand_drift_cm_vals.append(float(drift_cm.max()))
        colors.append(col)

    ax_xy.axhline(0.0, color="#2ca02c", linestyle=":", linewidth=1.2, label="理想直线 (Y = 0)")
    ax_xy.set_title("A. 6秒直行指令 (vx=+0.4) 俯视实际轨迹对比", fontsize=11, fontweight="bold")
    ax_xy.set_xlabel("前向位移 X (m)")
    ax_xy.set_ylabel("横向偏离 Y (m)")
    ax_xy.axis("equal")
    ax_xy.grid(True, alpha=0.28)
    ax_xy.legend(loc="upper left", fontsize=8.8)

    ax_yaw.axhline(0.0, color="#2ca02c", linestyle=":", linewidth=1.2)
    ax_yaw.set_title("B. 直行过程机身偏航角漂移曲线 (Symmetry 威力直观对比)", fontsize=11, fontweight="bold")
    ax_yaw.set_xlabel("时间 t (s)")
    ax_yaw.set_ylabel("偏航角 Yaw (度)")
    ax_yaw.grid(True, alpha=0.28)
    ax_yaw.legend(loc="upper left", fontsize=9)

    ax_stand.axhline(1.0, color="#d62728", linestyle="--", linewidth=1.5, label="Gate 1 门禁红线 (1.0 cm)")
    ax_stand.set_title("C. 10秒零速静站 XY 漂移对比 (检验零前溜与零原地踏步)", fontsize=11, fontweight="bold")
    ax_stand.set_xlabel("时间 t (s)")
    ax_stand.set_ylabel("水平漂移距离 (cm)")
    ax_stand.grid(True, alpha=0.28)
    ax_stand.legend(loc="upper left", fontsize=8.8)

    x_idx = np.arange(len(bar_labels))
    w = 0.25
    b1 = ax_bar.bar(x_idx - w, yaw_per_m_vals, width=w, color="#d62728", alpha=0.85, label="直行偏航 (°/m, 越低越好)")
    b2 = ax_bar.bar(x_idx, act_rate_vals, width=w, color="#1f77b4", alpha=0.85, label="动作变化率 RMS (越稳越好)")
    b3 = ax_bar.bar(x_idx + w, rf_ratio_vals, width=w, color="#2ca02c", alpha=0.85, label="后/前腿力矩比 (越低后髋越凉)")
    for bars in (b1, b2, b3):
        for bar in bars:
            h = bar.get_height()
            ax_bar.text(bar.get_x() + bar.get_width() / 2.0, h + 0.08, f"{h:.2f}", ha="center", va="bottom", fontsize=8)
    ax_bar.set_xticks(x_idx)
    ax_bar.set_xticklabels(bar_labels, fontsize=10, fontweight="bold")
    ax_bar.set_title("D. 关键物理指标同台对比（v4 → v8 → v14 逐代优化成效）", fontsize=11, fontweight="bold")
    ax_bar.set_ylabel("指标数值")
    ax_bar.grid(True, axis="y", alpha=0.28)
    ax_bar.legend(loc="upper right", fontsize=8.5)

    fig.suptitle("MuJoCo 闭环消融对照：为什么需要升 PD、加门控与加左右镜像对称", fontsize=14, fontweight="bold", y=0.99)
    fig.tight_layout(rect=[0, 0, 1, 0.96])
    fig.savefig(str(out_path), dpi=160)
    plt.close(fig)


def add_stage_backgrounds(ax, stage_bounds: np.ndarray, stage_names: list[str], top_labels: bool = False) -> None:
    """给共享时间轴子图加 6 工况浅色分区背景。"""
    palette = ["#e8f4f8", "#edf7ed", "#fff8e7", "#fdecea", "#f3e8fd", "#e8eaf6"]
    short_cn = {
        "stand_init": "[1]静站",
        "forward": "[2]前进",
        "stand_brake": "[3]急停",
        "reverse": "[4]倒车",
        "lateral": "[5]横移",
        "spin": "[6]转向",
    }
    for i, ((s0, s1), sname) in enumerate(zip(stage_bounds, stage_names)):
        ax.axvspan(float(s0), float(s1), color=palette[i % len(palette)], alpha=0.6, zorder=0)
        if top_labels:
            ax.text(
                0.5 * (float(s0) + float(s1)),
                1.03,
                short_cn.get(str(sname), str(sname)),
                transform=ax.get_xaxis_transform(),
                ha="center",
                va="bottom",
                fontsize=9.5,
                fontweight="bold",
                color="#222222",
            )


def plot_gait_and_posture(npz_path: Path, out_path: Path) -> None:
    """图 3: v14 21.5s 全工况速度跟踪、四足对角步态时序图、姿态与动作平滑度。"""
    d = np.load(npz_path)
    t = d["t"]
    cmd = d["cmd"]
    vel_b = d["vel_body"]
    feet = d["feet"]  # (N, 4) [FR, FL, RR, RL]
    euler = d["euler_deg"]
    pos = d["pos"]
    q = d["q"]
    q_des = d["q_des"]
    bounds = d["stage_bounds"]
    names = list(d["stage_names"])

    fig, axes = plt.subplots(4, 1, figsize=(16, 12), dpi=160, sharex=True, gridspec_kw={"height_ratios": [1.1, 1.0, 1.0, 1.1]})
    ax1, ax2, ax3, ax4 = axes

    for idx, ax in enumerate(axes):
        add_stage_backgrounds(ax, bounds, names, top_labels=(idx == 0))
        ax.grid(True, alpha=0.25)

    # A: 速度跟踪
    ax1.plot(t, cmd[:, 0], "k--", linewidth=1.4, label="指令前向 vx_cmd (m/s)")
    ax1.plot(t, vel_b[:, 0], "#1f77b4", linewidth=2.0, label="实测前向 vx_body (m/s)")
    ax1.plot(t, cmd[:, 1], color="#ff7f0e", linestyle=":", linewidth=1.5, label="指令横移 vy_cmd (m/s)")
    ax1.plot(t, vel_b[:, 1], "#2ca02c", linewidth=1.6, alpha=0.9, label="实测横移 vy_body (m/s)")
    ax1.set_ylabel("线速度 (m/s)")
    ax1.set_title("A. 六工况指令跟随曲线 (静站 → 前进 → 急停锁死 → 倒车 → 横移 → 转向)", fontsize=11, pad=22, fontweight="bold")
    ax1.legend(loc="upper right", ncol=2, fontsize=8.8)

    # B: 四足接触步态时序图 (Gait Diagram)
    foot_labels = ("FR (右前)", "FL (左前)", "RR (右后)", "RL (左后)")
    foot_colors = ("#1f77b4", "#ff7f0e", "#2ca02c", "#d62728")
    dt = float(t[1] - t[0]) if len(t) > 1 else 0.02
    for i in range(4):
        in_c = feet[:, i]
        # 找连续触地区间画条带
        edges = np.diff(np.concatenate(([False], in_c, [False])).astype(int))
        starts = np.where(edges == 1)[0]
        ends = np.where(edges == -1)[0]
        for s_i, e_i in zip(starts, ends):
            t0_seg = float(t[s_i])
            dur_seg = float((e_i - s_i) * dt)
            ax2.broken_barh([(t0_seg, dur_seg)], (3 - i - 0.34, 0.68), facecolors=foot_colors[i], alpha=0.88)
    ax2.set_yticks([3, 2, 1, 0])
    ax2.set_yticklabels(foot_labels, fontsize=9.5, fontweight="bold")
    ax2.set_ylim(-0.6, 3.6)
    ax2.set_ylabel("四足触地节律")
    ax2.set_title("B. 步态接触时序图（色块=触地支撑，空白=抬腿摆动；清晰可见静站4足全贴地与行进对角Trot交替）", fontsize=11, fontweight="bold")

    # C: 姿态角与身高
    ax3_r = ax3.twinx()
    ax3.plot(t, euler[:, 0], "#9467bd", linewidth=1.4, label="横滚 Roll (deg)")
    ax3.plot(t, euler[:, 1], "#d62728", linewidth=1.7, label="俯仰 Pitch (deg)")
    ax3_r.plot(t, pos[:, 2], "#17becf", linewidth=1.6, linestyle="--", label="质心高度 Z (m)")
    ax3.set_ylabel("车身倾角 (度)")
    ax3_r.set_ylabel("质心高度 Z (m)")
    ax3_r.set_ylim(0.20, 0.42)
    ax3.set_title("C. 23kg 高重心背负状态下的俯仰/横滚角与机身站高稳定性", fontsize=11, fontweight="bold")
    l1, lb1 = ax3.get_legend_handles_labels()
    l2, lb2 = ax3_r.get_legend_handles_labels()
    ax3.legend(l1 + l2, lb1 + lb2, loc="upper right", ncol=3, fontsize=8.8)

    # D: 关节指令 vs 实测追踪曲线 (展示前大腿 FR_thigh 与后大腿 RR_thigh)
    ax4.plot(t, q_des[:, 1], "#1f77b4", linestyle="--", linewidth=1.4, label="前腿大腿目标 FR_thigh_des (rad)")
    ax4.plot(t, q[:, 1], "#1f77b4", linewidth=1.8, alpha=0.85, label="前腿大腿实测 FR_thigh (rad)")
    ax4.plot(t, q_des[:, 7], "#2ca02c", linestyle="--", linewidth=1.4, label="后腿大腿目标 RR_thigh_des (rad)")
    ax4.plot(t, q[:, 7], "#2ca02c", linewidth=1.8, alpha=0.85, label="后腿大腿实测 RR_thigh (rad)")
    ax4.set_ylabel("关节角 (rad)")
    ax4.set_xlabel("仿真时间 t (s)")
    ax4.set_title("D. 关节位置跟踪与动作平滑度（Kp=40, Kd=1.0 紧跟无锯齿高频抖动）", fontsize=11, fontweight="bold")
    ax4.legend(loc="upper right", ncol=2, fontsize=8.8)

    fig.suptitle("phase1_v14_level 全工况巡检物理深度剖面 (MuJoCo 500Hz PD + 50Hz ONNX)", fontsize=14, fontweight="bold", y=0.995)
    fig.tight_layout(rect=[0, 0, 1, 0.96])
    fig.savefig(str(out_path), dpi=160)
    plt.close(fig)


def plot_torque_and_cooling(npz_path: Path, out_path: Path) -> None:
    """图 4: 后髋降温与四腿力矩均衡诊断图。"""
    d = np.load(npz_path)
    t = d["t"]
    tau = d["tau"]        # (N, 12)
    power = d["power"]    # (N, 12)
    stage_idx = d["stage_idx"]
    bounds = d["stage_bounds"]
    names = list(d["stage_names"])

    fig = plt.figure(figsize=(16, 10), dpi=160)
    gs = fig.add_gridspec(2, 2, height_ratios=[1.05, 1.0])
    ax_bar = fig.add_subplot(gs[0, :])
    ax_rms_t = fig.add_subplot(gs[1, 0])
    ax_pow_t = fig.add_subplot(gs[1, 1])

    # A: 静站 (stage 0) vs 前进 (stage 1) 12关节 RMS 力矩分组柱状图
    mask_stand = stage_idx == 0
    mask_fwd = stage_idx == 1
    rms_stand = np.sqrt(np.mean(tau[mask_stand] ** 2, axis=0))
    rms_fwd = np.sqrt(np.mean(tau[mask_fwd] ** 2, axis=0))

    x = np.arange(12)
    w = 0.36
    b1 = ax_bar.bar(x - w / 2, rms_stand, width=w, color="#2ca02c", alpha=0.88, label="[1] 零速静站 RMS 力矩 (Nm)")
    b2 = ax_bar.bar(x + w / 2, rms_fwd, width=w, color="#1f77b4", alpha=0.88, label="[2] 前进直行 RMS 力矩 (Nm)")
    for bars in (b1, b2):
        for bar in bars:
            h = bar.get_height()
            ax_bar.text(bar.get_x() + bar.get_width() / 2.0, h + 0.25, f"{h:.1f}", ha="center", va="bottom", fontsize=8)

    ymax_bar = max(float(rms_fwd.max()), float(rms_stand.max())) * 1.32
    ax_bar.axvline(5.5, color="#d62728", linestyle="--", linewidth=1.6)
    ax_bar.axvspan(5.5, 11.5, color="#e8f5e9", alpha=0.45, zorder=0)
    ax_bar.text(3.1, ymax_bar * 0.90, "前腿关节 (FR / FL 承担重心前移支撑)", ha="center", fontsize=10, fontweight="bold", color="#1f77b4")
    ax_bar.text(8.5, ymax_bar * 0.90, "后腿关节 (后髋 RR/RL_hip 与 thigh 保持低负载凉爽)", ha="center", fontsize=10, fontweight="bold", color="#2ca02c")
    ax_bar.set_xticks(x)
    ax_bar.set_xticklabels(JOINT_NAMES_12, fontsize=9.5, rotation=15)
    ax_bar.set_ylabel("关节 RMS 力矩 (Nm)")
    ax_bar.set_ylim(0, ymax_bar)
    ax_bar.set_title("A. 12 关节分部 RMS 力矩对比：验证后髋 (RR_hip/thigh, RL_hip/thigh) 低力矩不发热", fontsize=11.5, fontweight="bold")
    ax_bar.grid(True, axis="y", alpha=0.25)
    ax_bar.legend(loc="upper left", fontsize=9.5)

    # B: 21.5s 前腿 vs 后腿 & 后髋大腿瞬时/滑窗 RMS 力矩演化
    front_inst = np.sqrt(np.mean(tau[:, :6] ** 2, axis=1))
    rear_inst = np.sqrt(np.mean(tau[:, 6:] ** 2, axis=1))
    rear_ht_inst = np.sqrt(np.mean(tau[:, [6, 7, 9, 10]] ** 2, axis=1))

    add_stage_backgrounds(ax_rms_t, bounds, names, top_labels=True)
    ax_rms_t.plot(t, front_inst, "#1f77b4", linewidth=1.5, alpha=0.85, label="前6关节瞬时 RMS (Nm)")
    ax_rms_t.plot(t, rear_inst, "#2ca02c", linewidth=1.5, alpha=0.9, label="后6关节瞬时 RMS (Nm)")
    ax_rms_t.plot(t, rear_ht_inst, "#d62728", linewidth=1.3, alpha=0.85, label="后髋+后大腿4关节 RMS (Nm)")
    ax_rms_t.set_title("B. 全工况前腿 vs 后髋大腿受力曲线（停步即回落至 ~1.2 Nm）", fontsize=11, pad=26, fontweight="bold")
    ax_rms_t.set_xlabel("仿真时间 t (s)")
    ax_rms_t.set_ylabel("RMS 力矩 (Nm)")
    ax_rms_t.grid(True, alpha=0.25)
    ax_rms_t.legend(loc="upper right", fontsize=8.5)

    # C: 前腿 vs 后腿正机械功率和（防反电动势/供电冲击 XT30U）
    pow_front = np.sum(power[:, :6], axis=1)
    pow_rear = np.sum(power[:, 6:], axis=1)
    add_stage_backgrounds(ax_pow_t, bounds, names, top_labels=True)
    ax_pow_t.plot(t, pow_front, "#ff7f0e", linewidth=1.5, alpha=0.85, label=f"前腿总机械功率 (均 {pow_front.mean():.1f} W)")
    ax_pow_t.plot(t, pow_rear, "#9467bd", linewidth=1.5, alpha=0.85, label=f"后腿总机械功率 (均 {pow_rear.mean():.1f} W)")
    ax_pow_t.set_title("C. 前/后腿机械输出功率时序（静站归零、行走平稳无剧烈尖峰）", fontsize=11, pad=26, fontweight="bold")
    ax_pow_t.set_xlabel("仿真时间 t (s)")
    ax_pow_t.set_ylabel("机械正功率 (W)")
    ax_pow_t.grid(True, alpha=0.25)
    ax_pow_t.legend(loc="upper right", fontsize=8.5)

    fig.suptitle("后髋降温、四腿均衡与 XT30U 电源平顺性物理诊断 (phase1_v14_level)", fontsize=14, fontweight="bold", y=0.99)
    fig.tight_layout(rect=[0, 0, 1, 0.96])
    fig.savefig(str(out_path), dpi=160)
    plt.close(fig)


def main() -> None:
    parser = argparse.ArgumentParser(description="生成 Gate 1 全套可视化诊断图")
    parser.add_argument("--vis-dir", type=Path, default=REPO_ROOT / "visualizations")
    parser.add_argument("--logs-root", type=Path, default=REPO_ROOT / "logs/go2_piper_phase1")
    parser.add_argument("--copy-to-dir", type=Path, default=None, help="额外同步一份到指定目录 (如 artifact 目录)")
    args = parser.parse_args()

    setup_chinese_font()
    args.vis_dir.mkdir(parents=True, exist_ok=True)

    p1 = args.vis_dir / "01_training_evolution_v1_to_v14.png"
    p2 = args.vis_dir / "02_symmetry_and_baseline_ablation.png"
    p3 = args.vis_dir / "03_gait_and_posture_timeseries.png"
    p4 = args.vis_dir / "04_rear_hip_cooling_and_torque_profile.png"

    plot_training_evolution(args.logs_root, p1)
    print("Generated:", p1)

    plot_ablation_comparison(args.vis_dir, p2)
    print("Generated:", p2)

    showcase_npz = args.vis_dir / "phase1_v14_level_showcase_telemetry.npz"
    if showcase_npz.exists():
        plot_gait_and_posture(showcase_npz, p3)
        print("Generated:", p3)
        plot_torque_and_cooling(showcase_npz, p4)
        print("Generated:", p4)

    if args.copy_to_dir is not None:
        args.copy_to_dir.mkdir(parents=True, exist_ok=True)
        for src in (p1, p2, p3, p4, args.vis_dir / "phase1_v14_level_keyframes.png"):
            if src.exists():
                shutil.copy2(src, args.copy_to_dir / src.name)
                print("Copied to artifact:", args.copy_to_dir / src.name)


if __name__ == "__main__":
    main()

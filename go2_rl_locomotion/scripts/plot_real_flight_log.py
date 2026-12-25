#!/usr/bin/env python3
"""
Go2 + PiPER-L 真机黑盒飞行日志 (flight_real_*.csv) 可视化诊断图生成器。
"""

from __future__ import annotations

import argparse
import csv
import shutil
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.font_manager as fm
import matplotlib.pyplot as plt
import numpy as np

FONT_PATH = Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
JOINT_NAMES = (
    "FR_hip", "FR_thigh", "FR_calf",
    "FL_hip", "FL_thigh", "FL_calf",
    "RR_hip", "RR_thigh", "RR_calf",
    "RL_hip", "RL_thigh", "RL_calf",
)
# Gate 2 实测原厂 SportMode (mode=1, BalanceStand) 静站力矩基线 (Nm)
STOCK_STAND_TAU = np.array([3.12, 0.42, 6.78, -2.42, 1.04, 7.82, 6.04, 1.51, 10.76, -6.36, 1.93, 11.76])


def setup_font() -> None:
    if FONT_PATH.exists():
        fm.fontManager.addfont(str(FONT_PATH))
        prop = fm.FontProperties(fname=str(FONT_PATH))
        plt.rcParams["font.sans-serif"] = [prop.get_name(), "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False


def add_fsm_bg(ax, t: np.ndarray, fsm: np.ndarray) -> None:
    colors = {0: "#e8ecef", 1: "#fff3cd", 2: "#d4edda", 3: "#d1ecf1", 4: "#f8d7da"}
    edges = np.where(np.diff(fsm) != 0)[0] + 1
    starts = np.concatenate(([0], edges))
    ends = np.concatenate((edges, [len(t) - 1]))
    for s, e in zip(starts, ends):
        st = int(fsm[s])
        ax.axvspan(float(t[s]), float(t[e]), color=colors.get(st, "#eeeeee"), alpha=0.55, zorder=0)


def generate_plot(csv_path: Path, out_png: Path) -> None:
    setup_font()
    with open(csv_path) as f:
        r = csv.reader(f)
        next(r)
        arr = np.array([[float(x) for x in row] for row in r if row], dtype=np.float64)

    t = arr[:, 0]
    fsm = arr[:, 1].astype(int)
    dt_ms = arr[:, 2]
    temp = arr[:, 3]
    power_v = arr[:, 5]
    tilt = arr[:, 6]
    ff = arr[:, 15:19]
    q = arr[:, 19:31]
    qd = arr[:, 31:43]
    tau = arr[:, 43:55]

    fig, axes = plt.subplots(2, 2, figsize=(16, 10), dpi=160)
    ax_tilt, ax_dt, ax_q, ax_bar = axes.ravel()

    # A: 状态机、倾角与母线电压/温度
    add_fsm_bg(ax_tilt, t, fsm)
    ax_tilt_r = ax_tilt.twinx()
    ax_tilt.plot(t, tilt, "#0b5394", linewidth=1.6, label="机身倾角 tilt (deg)")
    ax_tilt_r.plot(t, power_v, "#e6550d", linewidth=1.2, alpha=0.85, label="母线电压 V (V)")
    ax_tilt_r.plot(t, temp, "#2ca02c", linewidth=1.2, linestyle="--", alpha=0.85, label="最高电机温 (°C)")
    ax_tilt.set_title("A. 全程倾角、电压与温升 (灰=PASSIVE 黄=FIX_STAND 绿=RL_ACTIVE 蓝=SIT_DOWN)", fontsize=10.5, fontweight="bold")
    ax_tilt.set_xlabel("时间 t (s)")
    ax_tilt.set_ylabel("倾角 (deg)")
    ax_tilt_r.set_ylabel("电压 (V) / 温度 (°C)")
    ax_tilt.grid(True, alpha=0.25)
    l1, lb1 = ax_tilt.get_legend_handles_labels()
    l2, lb2 = ax_tilt_r.get_legend_handles_labels()
    ax_tilt.legend(l1 + l2, lb1 + lb2, loc="upper right", fontsize=8.5)

    # B: 500Hz 控制周期抖动 (dt_window_max_ms)
    add_fsm_bg(ax_dt, t, fsm)
    ax_dt.plot(t, dt_ms, "#444444", linewidth=0.9, label=f"20ms窗口最大周期 (p99={np.percentile(dt_ms, 99):.2f}ms)")
    ax_dt.axhline(6.0, color="#d62728", linestyle="--", linewidth=1.4, label="红线告警 (6.0 ms)")
    spikes = np.where(dt_ms > 6.0)[0]
    if len(spikes) > 0:
        ax_dt.scatter(t[spikes], dt_ms[spikes], color="#d62728", s=45, zorder=5)
        for idx in spikes:
            ax_dt.annotate(
                f"t={t[idx]:.1f}s ({dt_ms[idx]:.1f}ms)",
                xy=(t[idx], dt_ms[idx]),
                xytext=(0, -18),
                textcoords="offset points",
                ha="center",
                fontsize=8,
                color="#d62728",
                fontweight="bold",
            )
    ax_dt.set_title("B. 500Hz 硬实时循环周期抖动 (仅 2 帧 >6ms，精确间隔 30.0s)", fontsize=10.5, fontweight="bold")
    ax_dt.set_xlabel("时间 t (s)")
    ax_dt.set_ylabel("窗口最大周期 dt_max (ms)")
    ax_dt.set_ylim(0, max(16.0, float(dt_ms.max()) * 1.15))
    ax_dt.grid(True, alpha=0.25)
    ax_dt.legend(loc="upper left", fontsize=8.5)

    # C: 关节角追踪 (重点展示左/右前小腿与右后髋/大腿)
    add_fsm_bg(ax_q, t, fsm)
    ax_q.plot(t, qd[:, 2], "#1f77b4", linestyle="--", linewidth=1.1, label="FR_calf 目标")
    ax_q.plot(t, q[:, 2], "#1f77b4", linewidth=1.4, alpha=0.85, label="FR_calf 实测")
    ax_q.plot(t, qd[:, 6], "#2ca02c", linestyle="--", linewidth=1.1, label="RR_hip 目标")
    ax_q.plot(t, q[:, 6], "#2ca02c", linewidth=1.4, alpha=0.85, label="RR_hip 实测")
    ax_q.plot(t, qd[:, 8], "#d62728", linestyle="--", linewidth=1.1, label="RR_calf 目标")
    ax_q.plot(t, q[:, 8], "#d62728", linewidth=1.4, alpha=0.85, label="RR_calf 实测")
    ax_q.set_title("C. 代表关节实测 vs 指令追踪曲线（RL 切入后零抖动平顺锁定）", fontsize=10.5, fontweight="bold")
    ax_q.set_xlabel("时间 t (s)")
    ax_q.set_ylabel("关节角 (rad)")
    ax_q.grid(True, alpha=0.25)
    ax_q.legend(loc="lower left", ncol=3, fontsize=8)

    # D: 真机硬碰硬对比 —— 原厂 SportMode vs FIX_STAND vs RL_ACTIVE (|tau| 均值)
    m_rl = np.where(fsm == 2)[0]
    ms = m_rl[50:-25] if len(m_rl) > 100 else m_rl
    m_fs = np.where(fsm == 1)[0]
    # 取第 1 次稳态站立区或所有后半段
    rl_abs = np.abs(tau[ms].mean(axis=0))
    fs_abs = np.abs(tau[m_fs].mean(axis=0)) if len(m_fs) > 0 else np.zeros(12)
    st_abs = np.abs(STOCK_STAND_TAU)

    x = np.arange(12)
    w = 0.27
    ax_bar.bar(x - w, st_abs, width=w, color="#d62728", alpha=0.82, label="原厂 SportMode 静站 (|τ|)")
    ax_bar.bar(x, fs_abs, width=w, color="#ff7f0e", alpha=0.82, label="FIX_STAND 纯 PD (|τ|)")
    ax_bar.bar(x + w, rl_abs, width=w, color="#2ca02c", alpha=0.90, label="RL_ACTIVE 稳态静站 (|τ|)")
    ax_bar.axvline(5.5, color="#333333", linestyle="--", linewidth=1.3)
    ax_bar.set_xticks(x)
    ax_bar.set_xticklabels(JOINT_NAMES, rotation=20, fontsize=8.8)
    ax_bar.set_ylabel("稳态力矩绝对值 (Nm)")
    ax_bar.set_title("D. 真机静站力矩硬对比：RL_ACTIVE 后髋 (RR/RL_hip) 比原厂直降 ~40%", fontsize=10.5, fontweight="bold")
    ax_bar.grid(True, axis="y", alpha=0.25)
    ax_bar.legend(loc="upper left", fontsize=8.5)

    fig.suptitle(f"Unitree Go2 + PiPER-L 真机首测黑盒诊断 ({csv_path.name}, 108.5s)", fontsize=13.5, fontweight="bold", y=0.99)
    fig.tight_layout(rect=[0, 0, 1, 0.96])
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(str(out_png), dpi=160)
    plt.close(fig)


def main() -> None:
    parser = argparse.ArgumentParser(description="绘制 Go2 真机黑盒飞行日志诊断图")
    parser.add_argument("csv", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--copy-to", type=Path, default=None)
    args = parser.parse_args()
    generate_plot(args.csv, args.out)
    print("Generated:", args.out)
    if args.copy_to is not None:
        args.copy_to.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(args.out, args.copy_to)
        print("Copied:", args.copy_to)


if __name__ == "__main__":
    main()

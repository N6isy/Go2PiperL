#!/usr/bin/env python3
"""Unitree Go2 EDU + 背负 PiPER-L Isaac Lab + RSL-RL PPO 训练入口（Phase 1 / Phase 2）。

用法示例（在 conda isaaclab 环境中运行）：
  python scripts/train_isaaclab.py --phase 1 --num_envs 1024 --max_iterations 2000 --headless
"""

from __future__ import annotations

import argparse
from datetime import datetime
import json
import os
from pathlib import Path
import sys


PKG_ROOT = Path(__file__).resolve().parents[1]
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))


def _check_calibration_gate(allow_unverified: bool) -> dict:
    manifest_path = PKG_ROOT / "assets/composite_model_manifest.json"
    if not manifest_path.is_file():
        raise FileNotFoundError(
            f"缺少复合模型清单 {manifest_path}，请先运行 python scripts/build_and_verify_composite.py"
        )
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    if not manifest.get("cross_check", {}).get("passed", False):
        raise RuntimeError("复合模型质量/质心自检未通过，拒绝启动训练！")
    if not manifest.get("operator_verified", False) and not allow_unverified:
        raise RuntimeError(
            "Gate 0 实机称重尚未确认 (operator_verified=false)！\n"
            "请先在 configs/physical_calibration.yaml 填入实测称重与卷尺数据、设置 operator_verified: true "
            "并重跑 scripts/build_and_verify_composite.py。\n"
            "（若仅作代码冒烟测试，可显式传入 --allow-unverified-smoke）"
        )
    return manifest


def main() -> int:
    parser = argparse.ArgumentParser(description="Go2 EDU + PiPER-L RL 训练脚本")
    parser.add_argument("--phase", type=int, choices=(1, 2), default=1, help="训练阶段：1=带载平地稳走，2=俯身+抗挥臂")
    parser.add_argument("--num_envs", type=int, default=1024, help="并行环境数（RTX 5070 8GB 建议 1024~1536）")
    parser.add_argument("--max_iterations", type=int, default=2000, help="PPO 训练迭代次数")
    parser.add_argument("--seed", type=int, default=42, help="随机种子")
    parser.add_argument("--resume", type=Path, default=None, help="续训或 Phase 1->2 热启动的 checkpoint (.pt) 路径")
    parser.add_argument("--run_name", type=str, default="", help="本次实验附加后缀名")
    parser.add_argument("--allow-unverified-smoke", action="store_true", help="仅限未实测先验模型的冒烟测试放行")

    from isaaclab.app import AppLauncher

    AppLauncher.add_app_launcher_args(parser)
    args = parser.parse_args()

    manifest = _check_calibration_gate(args.allow_unverified_smoke)
    print(
        f"[INFO] 复合模型就绪: M={manifest['urdf']['final_mass_kg']} kg, "
        f"CoM={manifest['urdf']['final_com_m']} m, operator_verified={manifest['operator_verified']}"
    )

    app_launcher = AppLauncher(args)
    simulation_app = app_launcher.app

    try:
        import traceback
        import gymnasium as gym
        import torch
        from isaaclab.utils.io import dump_yaml
        from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper
        from rsl_rl.runners import OnPolicyRunner

        from go2_rl_lab.isaac_task import register_go2_piper_tasks
        from go2_rl_lab.isaac_task.env_cfg import Go2PiperPhase1EnvCfg, Go2PiperPhase2EnvCfg
        from go2_rl_lab.isaac_task.ppo_cfg import Go2PiperPPORunnerCfg

        torch.backends.cuda.matmul.allow_tf32 = True
        torch.backends.cudnn.allow_tf32 = True

        register_go2_piper_tasks()
        task_id = "Go2Piper-Flat-Phase1-v0" if args.phase == 1 else "Go2Piper-Flat-Phase2-v0"
        env_cfg = Go2PiperPhase1EnvCfg() if args.phase == 1 else Go2PiperPhase2EnvCfg()
        env_cfg.scene.num_envs = int(args.num_envs)
        env_cfg.seed = int(args.seed)

        agent_cfg = Go2PiperPPORunnerCfg()
        agent_cfg.experiment_name = f"go2_piper_phase{args.phase}"
        agent_cfg.max_iterations = int(args.max_iterations)
        agent_cfg.seed = int(args.seed)

        stamp = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
        suffix = f"_{args.run_name}" if args.run_name else ""
        log_dir = PKG_ROOT / "logs" / agent_cfg.experiment_name / f"{stamp}{suffix}"
        log_dir.mkdir(parents=True, exist_ok=True)
        env_cfg.log_dir = str(log_dir)

        env = gym.make(task_id, cfg=env_cfg)
        env = RslRlVecEnvWrapper(env, clip_actions=agent_cfg.clip_actions)

        agent_dict = agent_cfg.to_dict()
        for key in ("actor", "critic"):
            if isinstance(agent_dict.get(key), dict):
                for deprecated_k in ("stochastic", "init_noise_std", "noise_std_type", "state_dependent_std"):
                    agent_dict[key].pop(deprecated_k, None)
        runner = OnPolicyRunner(env, agent_dict, log_dir=str(log_dir), device=agent_cfg.device)
        if args.resume is not None:
            resume_path = args.resume.expanduser().resolve()
            print(f"[INFO] 从 checkpoint 加载权重: {resume_path}")
            runner.load(str(resume_path))

        dump_yaml(str(log_dir / "params" / "env.yaml"), env_cfg)
        dump_yaml(str(log_dir / "params" / "agent.yaml"), agent_cfg)
        (log_dir / "params" / "composite_model_manifest.json").write_text(
            json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
        )

        runner.learn(num_learning_iterations=agent_cfg.max_iterations, init_at_random_ep_len=True)
        env.close()
        print(f"[DONE] 训练完成，日志与模型保存在: {log_dir}", flush=True)
        simulation_app.close()
        return 0
    except Exception:
        traceback.print_exc()
        sys.stdout.flush()
        sys.stderr.flush()
        os._exit(1)


if __name__ == "__main__":
    raise SystemExit(main())

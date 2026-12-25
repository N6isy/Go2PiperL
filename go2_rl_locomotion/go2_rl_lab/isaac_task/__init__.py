"""Gymnasium 注册 Go2 EDU + 背负 PiPER-L Phase 1 与 Phase 2 强化学习任务。"""

from __future__ import annotations

import gymnasium as gym


def register_go2_piper_tasks() -> None:
    if "Go2Piper-Flat-Phase1-v0" not in gym.envs.registry:
        gym.register(
            id="Go2Piper-Flat-Phase1-v0",
            entry_point="isaaclab.envs:ManagerBasedRLEnv",
            disable_env_checker=True,
            kwargs={
                "env_cfg_entry_point": f"{__name__}.env_cfg:Go2PiperPhase1EnvCfg",
                "rsl_rl_cfg_entry_point": f"{__name__}.ppo_cfg:Go2PiperPPORunnerCfg",
            },
        )
    if "Go2Piper-Flat-Phase2-v0" not in gym.envs.registry:
        gym.register(
            id="Go2Piper-Flat-Phase2-v0",
            entry_point="isaaclab.envs:ManagerBasedRLEnv",
            disable_env_checker=True,
            kwargs={
                "env_cfg_entry_point": f"{__name__}.env_cfg:Go2PiperPhase2EnvCfg",
                "rsl_rl_cfg_entry_point": f"{__name__}.ppo_cfg:Go2PiperPPORunnerCfg",
            },
        )

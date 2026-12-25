# Copyright (c) 2024-2026 Ziqi Fan
# SPDX-License-Identifier: Apache-2.0

import gymnasium as gym

from custom_config import SUPPORTED_POLICIES, SUPPORTED_ROBOTS, SUPPORTED_TERRAINS


_AGENT_CFG = f"{__name__}.rsl_rl_ppo_cfg:ComposedPPORunnerCfg"

_BASE_ENVS = {
    "unitree_a1": (
        "robot_lab.tasks.manager_based.locomotion.velocity.config.quadruped.unitree_a1.rough_env_cfg:"
        "UnitreeA1RoughEnvCfg"
    ),
    "unitree_b2": (
        "robot_lab.tasks.manager_based.locomotion.velocity.config.quadruped.unitree_b2.rough_env_cfg:"
        "UnitreeB2RoughEnvCfg"
    ),
    "unitree_go2": (
        "robot_lab.tasks.manager_based.locomotion.velocity.config.quadruped.unitree_go2.rough_env_cfg:"
        "UnitreeGo2RoughEnvCfg"
    ),
    "unitree_g1": (
        "robot_lab.tasks.manager_based.locomotion.velocity.config.humanoid.unitree_g1.rough_env_cfg:"
        "UnitreeG1RoughEnvCfg"
    ),
    "unitree_h1": (
        "robot_lab.tasks.manager_based.locomotion.velocity.config.humanoid.unitree_h1.rough_env_cfg:"
        "UnitreeH1RoughEnvCfg"
    ),
    "unitree_go2w": (
        "robot_lab.tasks.manager_based.locomotion.velocity.config.wheeled.unitree_go2w.rough_env_cfg:"
        "UnitreeGo2WRoughEnvCfg"
    ),
    "unitree_b2_piper": (
        "robot_lab.tasks.manager_based.locomotion.velocity.config.quadruped.unitree_b2_piper.rough_env_cfg:"
        "UnitreeB2PiperRoughEnvCfg"
    ),
}

_WRAPPER_PREFIX = {
    "unitree_a1": "UnitreeA1",
    "unitree_b2": "UnitreeB2",
    "unitree_go2": "UnitreeGo2",
    "unitree_g1": "UnitreeG1",
    "unitree_h1": "UnitreeH1",
    "unitree_go2w": "UnitreeGo2W",
    "unitree_b2_piper": "UnitreeB2Piper",
}


def _env_cfg_entry(robot: str, terrain: str) -> str:
    if terrain == "random":
        return _BASE_ENVS[robot]
    suffix = {"ATEC-A": "AtecA", "ATEC-D": "AtecD"}[terrain]
    return f"{__name__}.terrain_wrappers:{_WRAPPER_PREFIX[robot]}{suffix}EnvCfg"


if set(_BASE_ENVS) != set(SUPPORTED_ROBOTS):
    raise RuntimeError("Composed robot registry and custom_config.SUPPORTED_ROBOTS are inconsistent.")

for _robot in SUPPORTED_ROBOTS:
    for _terrain in SUPPORTED_TERRAINS:
        for _policy in SUPPORTED_POLICIES:
            gym.register(
                id=f"{_robot}_{_terrain}_{_policy}",
                entry_point="isaaclab.envs:ManagerBasedRLEnv",
                disable_env_checker=True,
                kwargs={
                    "env_cfg_entry_point": _env_cfg_entry(_robot, _terrain),
                    "rsl_rl_cfg_entry_point": _AGENT_CFG,
                },
            )

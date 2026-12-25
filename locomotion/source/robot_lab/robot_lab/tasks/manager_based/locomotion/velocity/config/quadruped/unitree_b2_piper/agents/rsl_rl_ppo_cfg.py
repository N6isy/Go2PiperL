# Copyright (c) 2024-2026 Ziqi Fan
# SPDX-License-Identifier: Apache-2.0

from isaaclab.utils import configclass

from isaaclab_rl.rsl_rl import RslRlOnPolicyRunnerCfg, RslRlPpoAlgorithmCfg

from robot_lab.tasks.manager_based.locomotion.velocity.config.composed.rsl_rl_ppo_cfg import make_policy_cfg

try:
    from custom_config import get_config_value
except ModuleNotFoundError:
    def get_config_value(path, default=None):
        return default


def _cfg(path, default=None):
    value = get_config_value(path, None)
    return default if value is None else value


@configclass
class UnitreeB2PiperRoughPPORunnerCfg(RslRlOnPolicyRunnerCfg):
    num_steps_per_env = int(_cfg("train.ppo.num_steps_per_env", 24))
    max_iterations = int(_cfg("train.max_iterations", 20000))
    save_interval = int(_cfg("train.ppo.save_interval", 100))
    experiment_name = _cfg("train.ppo.experiment_name", "unitree_b2_piper_rough")
    policy = make_policy_cfg()
    algorithm = RslRlPpoAlgorithmCfg(
        value_loss_coef=1.0,
        use_clipped_value_loss=True,
        clip_param=0.2,
        entropy_coef=float(_cfg("train.ppo.entropy_coef", 0.002)),
        num_learning_epochs=int(_cfg("train.ppo.num_learning_epochs", 5)),
        num_mini_batches=int(_cfg("train.ppo.num_mini_batches", 4)),
        learning_rate=float(_cfg("train.ppo.learning_rate", 3.0e-4)),
        schedule=_cfg("train.ppo.schedule", "fixed"),
        gamma=0.99,
        lam=0.95,
        desired_kl=0.01,
        max_grad_norm=float(_cfg("train.ppo.max_grad_norm", 1.0)),
    )


@configclass
class UnitreeB2PiperFlatPPORunnerCfg(UnitreeB2PiperRoughPPORunnerCfg):
    def __post_init__(self):
        super().__post_init__()

        self.max_iterations = 5000
        self.experiment_name = "unitree_b2_piper_flat"

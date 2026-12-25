# Copyright (c) 2024-2026 Ziqi Fan
# SPDX-License-Identifier: Apache-2.0

from isaaclab.utils import configclass
from isaaclab_rl.rsl_rl import RslRlOnPolicyRunnerCfg, RslRlPpoActorCriticCfg, RslRlPpoAlgorithmCfg

from custom_config import get_active_task_name, get_config_value, get_task_components


@configclass
class RslRlPpoActActorCriticCfg(RslRlPpoActorCriticCfg):
    class_name: str = "ActActorCritic"
    base_obs_dim: int = 76
    use_depth: bool = False
    depth_flat_dim: int = 187
    depth_shape: list[int] = [1, 17, 11]
    use_vision: bool = False
    vision_flat_dim: int = 12288
    vision_shape: list[int] = [3, 64, 64]
    vision_backbone_pretrained: bool = False
    chunk_size: int = 100
    latent_dim: int = 32
    transformer_embed_dim: int = 512
    transformer_heads: int = 8
    transformer_encoder_layers: int = 4
    transformer_decoder_layers: int = 7
    transformer_feedforward_dim: int = 3200
    transformer_dropout: float = 0.1
    transformer_activation: str = "relu"
    mean_chunk_action: bool = False


def _task() -> str | None:
    return get_active_task_name()


def _policy(path: str, default):
    return get_config_value(f"policy.{path}", default)


def _train(path: str, default):
    return get_config_value(f"train.{path}", default)


def make_policy_cfg():
    common_kwargs = dict(
        init_noise_std=float(_policy("init_noise_std", 1.0)),
        actor_obs_normalization=bool(_policy("actor_obs_normalization", False)),
        critic_obs_normalization=bool(_policy("critic_obs_normalization", False)),
        actor_hidden_dims=_policy("actor_hidden_dims", [512, 256, 128]),
        critic_hidden_dims=_policy("critic_hidden_dims", [512, 256, 128]),
        activation=_policy("activation", "elu"),
    )

    policy_name = str(get_config_value("policy.name", "mlp"))
    if policy_name != "act":
        return RslRlPpoActorCriticCfg(**common_kwargs)

    return RslRlPpoActActorCriticCfg(
        **common_kwargs,
        base_obs_dim=int(_policy("act.base_obs_dim", 76)),
        use_depth=bool(_policy("act.depth.enabled", False)),
        depth_flat_dim=int(_policy("act.depth.flat_dim", 187)),
        depth_shape=_policy("act.depth.shape", [1, 17, 11]),
        use_vision=bool(_policy("act.vision.enabled", False)),
        vision_flat_dim=int(_policy("act.vision.flat_dim", 12288)),
        vision_shape=_policy("act.vision.shape", [3, 64, 64]),
        vision_backbone_pretrained=bool(_policy("act.vision.backbone_pretrained", False)),
        chunk_size=int(_policy("act.chunk_size", 100)),
        latent_dim=int(_policy("act.latent_dim", 32)),
        transformer_embed_dim=int(_policy("act.transformer_embed_dim", 512)),
        transformer_heads=int(_policy("act.transformer_heads", 8)),
        transformer_encoder_layers=int(_policy("act.transformer_encoder_layers", 4)),
        transformer_decoder_layers=int(_policy("act.transformer_decoder_layers", 7)),
        transformer_feedforward_dim=int(_policy("act.transformer_feedforward_dim", 3200)),
        transformer_dropout=float(_policy("act.transformer_dropout", 0.1)),
        transformer_activation=_policy("act.transformer_activation", "relu"),
        mean_chunk_action=bool(_policy("act.mean_chunk_action", False)),
    )


def _experiment_name() -> str:
    task = _task()
    explicit = _train("ppo.experiment_name", None)
    if explicit:
        return str(explicit)
    components = get_task_components(task)
    return "_".join(value for value in (components.get("robot"), components.get("terrain"), components.get("policy")) if value)


@configclass
class ComposedPPORunnerCfg(RslRlOnPolicyRunnerCfg):
    num_steps_per_env = int(_train("ppo.num_steps_per_env", 24))
    max_iterations = int(_train("max_iterations", 20000))
    save_interval = int(_train("ppo.save_interval", 100))
    experiment_name = _experiment_name()
    policy = make_policy_cfg()
    algorithm = RslRlPpoAlgorithmCfg(
        value_loss_coef=1.0,
        use_clipped_value_loss=True,
        clip_param=0.2,
        entropy_coef=float(_train("ppo.entropy_coef", 0.01)),
        num_learning_epochs=int(_train("ppo.num_learning_epochs", 5)),
        num_mini_batches=int(_train("ppo.num_mini_batches", 4)),
        learning_rate=float(_train("ppo.learning_rate", 1.0e-3)),
        schedule=_train("ppo.schedule", "adaptive"),
        gamma=0.99,
        lam=0.95,
        desired_kl=0.01,
        max_grad_norm=float(_train("ppo.max_grad_norm", 1.0)),
    )

from __future__ import annotations

import math
from typing import Any, NoReturn

import torch
import torch.nn as nn
from tensordict import TensorDict
from torch.distributions import Normal

from rsl_rl.networks import EmpiricalNormalization, MLP


class _InputSpec:
    def __init__(self, in_features: int):
        self.in_features = in_features


class FrozenBatchNorm2d(nn.Module):
    """Frozen batch norm used by the ResNet18 backbone in ACT."""

    def __init__(self, num_features: int):
        super().__init__()
        self.register_buffer("weight", torch.ones(num_features))
        self.register_buffer("bias", torch.zeros(num_features))
        self.register_buffer("running_mean", torch.zeros(num_features))
        self.register_buffer("running_var", torch.ones(num_features))

    def _load_from_state_dict(
        self,
        state_dict: dict[str, torch.Tensor],
        prefix: str,
        local_metadata: dict,
        strict: bool,
        missing_keys: list[str],
        unexpected_keys: list[str],
        error_msgs: list[str],
    ) -> None:
        state_dict.pop(prefix + "num_batches_tracked", None)
        super()._load_from_state_dict(
            state_dict, prefix, local_metadata, strict, missing_keys, unexpected_keys, error_msgs
        )

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        scale = self.weight.reshape(1, -1, 1, 1) * (self.running_var.reshape(1, -1, 1, 1) + 1e-5).rsqrt()
        bias = self.bias.reshape(1, -1, 1, 1) - self.running_mean.reshape(1, -1, 1, 1) * scale
        return x * scale + bias


class ActResNet18(nn.Module):
    """ACT's ResNet18 feature map extractor for one flattened camera observation."""

    def __init__(self, in_channels: int, height: int, width: int, hidden_dim: int, pretrained: bool):
        super().__init__()
        try:
            from torchvision.models import ResNet18_Weights, resnet18
        except ImportError as exc:
            raise ImportError("ACT visual observations require torchvision.") from exc

        weights = ResNet18_Weights.IMAGENET1K_V1 if pretrained else None
        backbone = resnet18(weights=weights, norm_layer=FrozenBatchNorm2d)
        if in_channels != 3:
            old_conv = backbone.conv1
            new_conv = nn.Conv2d(
                in_channels,
                old_conv.out_channels,
                kernel_size=old_conv.kernel_size,
                stride=old_conv.stride,
                padding=old_conv.padding,
                bias=False,
            )
            with torch.no_grad():
                if in_channels == 1:
                    new_conv.weight.copy_(old_conv.weight.mean(dim=1, keepdim=True))
                else:
                    repeats = math.ceil(in_channels / 3)
                    new_conv.weight.copy_(old_conv.weight.repeat(1, repeats, 1, 1)[:, :in_channels] * (3 / in_channels))
            backbone.conv1 = new_conv

        self.in_channels = int(in_channels)
        self.height = int(height)
        self.width = int(width)
        self.pixels = self.in_channels * self.height * self.width
        self.backbone = nn.Sequential(*list(backbone.children())[:-2])
        self.input_proj = nn.Conv2d(512, hidden_dim, kernel_size=1)

    def forward(self, flat_image: torch.Tensor) -> torch.Tensor:
        image = flat_image[..., : self.pixels].reshape(-1, self.in_channels, self.height, self.width)
        return self.input_proj(self.backbone(image))


def _sine_position_embedding(feature_map: torch.Tensor) -> torch.Tensor:
    """ACT/DETR two-dimensional sine position embedding."""

    batch_size, channels, height, width = feature_map.shape
    if channels % 2:
        raise ValueError(f"ACT hidden dimension must be even, got {channels}.")
    y = torch.ones((batch_size, height, width), device=feature_map.device, dtype=torch.float32).cumsum(1)
    x = torch.ones_like(y).cumsum(2)
    scale = 2 * math.pi
    y = y / (y[:, -1:, :] + 1e-6) * scale
    x = x / (x[:, :, -1:] + 1e-6) * scale
    num_pos_feats = channels // 2
    dim_t = torch.arange(num_pos_feats, device=feature_map.device, dtype=torch.float32)
    dim_t = 10000 ** (2 * torch.div(dim_t, 2, rounding_mode="floor") / num_pos_feats)
    pos_x = x[..., None] / dim_t
    pos_y = y[..., None] / dim_t
    pos_x = torch.stack((pos_x[..., 0::2].sin(), pos_x[..., 1::2].cos()), dim=-1).flatten(-2)
    pos_y = torch.stack((pos_y[..., 0::2].sin(), pos_y[..., 1::2].cos()), dim=-1).flatten(-2)
    return torch.cat((pos_y, pos_x), dim=-1).permute(0, 3, 1, 2).to(feature_map.dtype)


def _image_shape(shape: tuple[int, ...] | list[int], default_channels: int, default_height: int, default_width: int):
    values = list(shape)
    if len(values) == 3:
        return int(values[0]), int(values[1]), int(values[2])
    if len(values) == 2:
        return int(default_channels), int(values[0]), int(values[1])
    return int(default_channels), int(default_height), int(default_width)


class ActActor(nn.Module):
    """ACT policy decoder exposed through the ordinary RSL-RL actor interface."""

    def __init__(
        self,
        input_dim: int,
        num_actions: int,
        base_obs_dim: int = 76,
        use_depth: bool = False,
        depth_flat_dim: int = 187,
        depth_shape: tuple[int, ...] | list[int] = (1, 17, 11),
        use_vision: bool = False,
        vision_flat_dim: int = 12288,
        vision_shape: tuple[int, ...] | list[int] = (3, 64, 64),
        vision_backbone_pretrained: bool = False,
        chunk_size: int = 100,
        latent_dim: int = 32,
        transformer_embed_dim: int = 512,
        transformer_heads: int = 8,
        transformer_encoder_layers: int = 4,
        transformer_decoder_layers: int = 7,
        transformer_feedforward_dim: int = 3200,
        transformer_dropout: float = 0.1,
        transformer_activation: str = "relu",
        mean_chunk_action: bool = False,
    ):
        super().__init__()
        self.input_dim = int(input_dim)
        self.num_actions = int(num_actions)
        self.mean_chunk_action = bool(mean_chunk_action)
        self._input_spec = _InputSpec(self.input_dim)

        configured_base_dim = max(0, int(base_obs_dim))
        self.base_obs_dim = min(configured_base_dim, self.input_dim)
        remaining_dim = max(0, self.input_dim - self.base_obs_dim)

        self.depth_flat_dim = 0
        if bool(use_depth) and remaining_dim > 0:
            self.depth_flat_dim = min(max(0, int(depth_flat_dim)), remaining_dim)
            remaining_dim -= self.depth_flat_dim
        if self.depth_flat_dim > 0:
            depth_channels, depth_height, depth_width = _image_shape(depth_shape, 1, 17, 11)
            self.depth_encoder = ActResNet18(
                depth_channels, depth_height, depth_width, int(transformer_embed_dim), vision_backbone_pretrained
            )
        else:
            self.depth_encoder = None

        self.vision_flat_dim = 0
        if bool(use_vision) and remaining_dim > 0:
            self.vision_flat_dim = min(max(0, int(vision_flat_dim)), remaining_dim)
            remaining_dim -= self.vision_flat_dim
        if self.vision_flat_dim > 0:
            vision_channels, vision_height, vision_width = _image_shape(vision_shape, 3, 64, 64)
            self.vision_encoder = ActResNet18(
                vision_channels, vision_height, vision_width, int(transformer_embed_dim), vision_backbone_pretrained
            )
        else:
            self.vision_encoder = None

        hidden_dim = int(transformer_embed_dim)
        self.state_proj = nn.Linear(self.base_obs_dim, hidden_dim)
        self.latent_proj = nn.Linear(int(latent_dim), hidden_dim)
        self.register_buffer("zero_latent", torch.zeros(int(latent_dim)), persistent=False)
        self.memory_pos_embed = nn.Embedding(2, hidden_dim)
        self.query_embed = nn.Embedding(max(1, int(chunk_size)), hidden_dim)
        encoder_layer = nn.TransformerEncoderLayer(
            d_model=hidden_dim,
            nhead=int(transformer_heads),
            dim_feedforward=int(transformer_feedforward_dim),
            dropout=float(transformer_dropout),
            activation=transformer_activation,
            batch_first=True,
            norm_first=False,
        )
        decoder_layer = nn.TransformerDecoderLayer(
            d_model=hidden_dim,
            nhead=int(transformer_heads),
            dim_feedforward=int(transformer_feedforward_dim),
            dropout=float(transformer_dropout),
            activation=transformer_activation,
            batch_first=True,
            norm_first=False,
        )
        self.transformer_encoder = nn.TransformerEncoder(encoder_layer, num_layers=int(transformer_encoder_layers))
        self.transformer_decoder = nn.TransformerDecoder(
            decoder_layer, num_layers=int(transformer_decoder_layers), norm=nn.LayerNorm(hidden_dim)
        )
        self.action_head = nn.Linear(hidden_dim, self.num_actions)
        for parameter in list(self.transformer_encoder.parameters()) + list(self.transformer_decoder.parameters()):
            if parameter.dim() > 1:
                nn.init.xavier_uniform_(parameter)

    @torch.jit.unused
    def __getitem__(self, index: int):
        if index != 0:
            raise IndexError(index)
        return self._input_spec

    def predict_chunk(self, obs: torch.Tensor) -> torch.Tensor:
        base_obs = obs[..., : self.base_obs_dim]
        batch_size = obs.shape[0]
        latent = self.zero_latent.unsqueeze(0).expand(batch_size, -1)
        memory = [self.latent_proj(latent).unsqueeze(1), self.state_proj(base_obs).unsqueeze(1)]
        positions = [self.memory_pos_embed.weight.unsqueeze(0).expand(batch_size, -1, -1)]
        cursor = self.base_obs_dim
        if self.depth_flat_dim > 0:
            depth_obs = obs[..., cursor : cursor + self.depth_flat_dim]
            depth_features = self.depth_encoder(depth_obs)
            memory.append(depth_features.flatten(2).transpose(1, 2))
            positions.append(_sine_position_embedding(depth_features).flatten(2).transpose(1, 2))
            cursor += self.depth_flat_dim
        if self.vision_flat_dim > 0:
            vision_obs = obs[..., cursor : cursor + self.vision_flat_dim]
            vision_features = self.vision_encoder(vision_obs)
            memory.append(vision_features.flatten(2).transpose(1, 2))
            positions.append(_sine_position_embedding(vision_features).flatten(2).transpose(1, 2))

        memory_tokens = torch.cat(memory, dim=1)
        position_tokens = torch.cat(positions, dim=1)
        encoded_memory = self.transformer_encoder(memory_tokens + position_tokens)
        action_queries = self.query_embed.weight.unsqueeze(0).expand(batch_size, -1, -1)
        decoded_queries = self.transformer_decoder(action_queries, encoded_memory)
        return self.action_head(decoded_queries)

    def forward(self, obs: torch.Tensor) -> torch.Tensor:
        action_chunk = self.predict_chunk(obs)
        if self.mean_chunk_action:
            return action_chunk.mean(dim=1)
        return action_chunk[:, 0, :]


class ActActorCritic(nn.Module):
    """Actor-critic wrapper matching the RSL-RL ActorCritic interface."""

    is_recurrent: bool = False

    def __init__(
        self,
        obs: TensorDict,
        obs_groups: dict[str, list[str]],
        num_actions: int,
        actor_obs_normalization: bool = False,
        critic_obs_normalization: bool = False,
        actor_hidden_dims: tuple[int, ...] | list[int] = (512, 256, 128),
        critic_hidden_dims: tuple[int, ...] | list[int] = (512, 256, 128),
        activation: str = "elu",
        init_noise_std: float = 1.0,
        noise_std_type: str = "scalar",
        state_dependent_std: bool = False,
        base_obs_dim: int = 76,
        use_depth: bool = False,
        depth_flat_dim: int = 187,
        depth_shape: tuple[int, ...] | list[int] = (1, 17, 11),
        use_vision: bool = False,
        vision_flat_dim: int = 12288,
        vision_shape: tuple[int, ...] | list[int] = (3, 64, 64),
        vision_backbone_pretrained: bool = False,
        chunk_size: int = 100,
        latent_dim: int = 32,
        transformer_embed_dim: int = 512,
        transformer_heads: int = 8,
        transformer_encoder_layers: int = 4,
        transformer_decoder_layers: int = 7,
        transformer_feedforward_dim: int = 3200,
        transformer_dropout: float = 0.1,
        transformer_activation: str = "relu",
        mean_chunk_action: bool = False,
        **kwargs: dict[str, Any],
    ) -> None:
        if kwargs:
            print("ActActorCritic.__init__ got unexpected arguments, ignored: " + str([key for key in kwargs]))
        if state_dependent_std:
            raise ValueError("ActActorCritic currently supports only state_dependent_std=False.")
        super().__init__()

        self.obs_groups = obs_groups
        num_actor_obs = 0
        for obs_group in obs_groups["policy"]:
            assert len(obs[obs_group].shape) == 2, "ActActorCritic only supports 1D observation groups."
            num_actor_obs += obs[obs_group].shape[-1]
        num_critic_obs = 0
        for obs_group in obs_groups["critic"]:
            assert len(obs[obs_group].shape) == 2, "ActActorCritic only supports 1D observation groups."
            num_critic_obs += obs[obs_group].shape[-1]

        self.state_dependent_std = False
        self.actor = ActActor(
            input_dim=num_actor_obs,
            num_actions=num_actions,
            base_obs_dim=base_obs_dim,
            use_depth=use_depth,
            depth_flat_dim=depth_flat_dim,
            depth_shape=depth_shape,
            use_vision=use_vision,
            vision_flat_dim=vision_flat_dim,
            vision_shape=vision_shape,
            vision_backbone_pretrained=vision_backbone_pretrained,
            chunk_size=chunk_size,
            latent_dim=latent_dim,
            transformer_embed_dim=transformer_embed_dim,
            transformer_heads=transformer_heads,
            transformer_encoder_layers=transformer_encoder_layers,
            transformer_decoder_layers=transformer_decoder_layers,
            transformer_feedforward_dim=transformer_feedforward_dim,
            transformer_dropout=transformer_dropout,
            transformer_activation=transformer_activation,
            mean_chunk_action=mean_chunk_action,
        )
        print(f"ACT Actor: {self.actor}")

        self.actor_obs_normalization = actor_obs_normalization
        if actor_obs_normalization:
            self.actor_obs_normalizer = EmpiricalNormalization(num_actor_obs)
        else:
            self.actor_obs_normalizer = torch.nn.Identity()

        self.critic = MLP(num_critic_obs, 1, critic_hidden_dims, activation)
        print(f"Critic MLP: {self.critic}")

        self.critic_obs_normalization = critic_obs_normalization
        if critic_obs_normalization:
            self.critic_obs_normalizer = EmpiricalNormalization(num_critic_obs)
        else:
            self.critic_obs_normalizer = torch.nn.Identity()

        self.noise_std_type = noise_std_type
        if self.noise_std_type == "scalar":
            self.std = nn.Parameter(init_noise_std * torch.ones(num_actions))
        elif self.noise_std_type == "log":
            self.log_std = nn.Parameter(torch.log(init_noise_std * torch.ones(num_actions)))
        else:
            raise ValueError(f"Unknown noise_std_type: {self.noise_std_type}. Should be 'scalar' or 'log'.")

        self.distribution = None
        Normal.set_default_validate_args(False)

    def reset(self, dones: torch.Tensor | None = None) -> None:
        pass

    def forward(self) -> NoReturn:
        raise NotImplementedError

    @property
    def action_mean(self) -> torch.Tensor:
        return self.distribution.mean

    @property
    def action_std(self) -> torch.Tensor:
        return self.distribution.stddev

    @property
    def entropy(self) -> torch.Tensor:
        return self.distribution.entropy().sum(dim=-1)

    def _update_distribution(self, obs: torch.Tensor) -> None:
        mean = self.actor(obs)
        if self.noise_std_type == "scalar":
            std = self.std.expand_as(mean)
        else:
            std = torch.exp(self.log_std).expand_as(mean)
        self.distribution = Normal(mean, std)

    def act(self, obs: TensorDict, **kwargs: dict[str, Any]) -> torch.Tensor:
        obs = self.get_actor_obs(obs)
        obs = self.actor_obs_normalizer(obs)
        self._update_distribution(obs)
        return self.distribution.sample()

    def act_inference(self, obs: TensorDict) -> torch.Tensor:
        obs = self.get_actor_obs(obs)
        obs = self.actor_obs_normalizer(obs)
        return self.actor(obs)

    def evaluate(self, obs: TensorDict, **kwargs: dict[str, Any]) -> torch.Tensor:
        obs = self.get_critic_obs(obs)
        obs = self.critic_obs_normalizer(obs)
        return self.critic(obs)

    def get_actor_obs(self, obs: TensorDict) -> torch.Tensor:
        obs_list = [obs[obs_group] for obs_group in self.obs_groups["policy"]]
        return torch.cat(obs_list, dim=-1)

    def get_critic_obs(self, obs: TensorDict) -> torch.Tensor:
        obs_list = [obs[obs_group] for obs_group in self.obs_groups["critic"]]
        return torch.cat(obs_list, dim=-1)

    def get_actions_log_prob(self, actions: torch.Tensor) -> torch.Tensor:
        return self.distribution.log_prob(actions).sum(dim=-1)

    def update_normalization(self, obs: TensorDict) -> None:
        if self.actor_obs_normalization:
            actor_obs = self.get_actor_obs(obs)
            self.actor_obs_normalizer.update(actor_obs)
        if self.critic_obs_normalization:
            critic_obs = self.get_critic_obs(obs)
            self.critic_obs_normalizer.update(critic_obs)

    def load_state_dict(self, state_dict: dict, strict: bool = True) -> bool:
        super().load_state_dict(state_dict, strict=strict)
        return True


def register_act_actor_critic() -> None:
    import rsl_rl.modules as rsl_modules
    import rsl_rl.runners.on_policy_runner as on_policy_runner

    rsl_modules.ActActorCritic = ActActorCritic
    on_policy_runner.ActActorCritic = ActActorCritic

"""Go2 EDU + 背负 PiPER-L 左右镜像对称性（Left-Right Morphological Symmetry）增强与正则损失。

物理说明：
- 机器人与背负机械臂（贴背基准位 [0°, 61°, -6°, 0°, -50°, 0°]）关于机身 X-Z 平面具备强对称性，
  而前后不对称（前有相机、后腿支撑角不同），因此仅施加**左右镜像对称**（2x 数据增强 + Mirror Loss）。
- 该模块只用于训练期 PPO 更新（Actor/Critic 部署网络结构与 265->12 契约维度零改动）。
"""

from __future__ import annotations

from typing import TYPE_CHECKING

import torch
from tensordict import TensorDict

from ..contract import HISTORY_LEN, SINGLE_OBS_DIM

if TYPE_CHECKING:
    from isaaclab.envs import ManagerBasedRLEnv

__all__ = ["compute_symmetric_states", "flip_obs_265_lr", "flip_act_12_lr", "flip_critic_priv_32_lr"]

# 12 腿关节（SDK 顺序 FR(0:3), FL(3:6), RR(6:9), RL(9:12)）左右镜像置换与符号
# hip (roll, X轴) 取反，thigh/calf (pitch, Y轴) 保号
_LEG_LR_PERM = (3, 4, 5, 0, 1, 2, 9, 10, 11, 6, 7, 8)
_LEG_LR_SIGN = (-1.0, 1.0, 1.0, -1.0, 1.0, 1.0, -1.0, 1.0, 1.0, -1.0, 1.0, 1.0)

# 6 臂关节（yaw, pitch, pitch, roll, pitch, roll）左右镜像符号（X-Z 平面镜像：yaw/roll 取反，pitch 保号）
_ARM_LR_SIGN = (-1.0, 1.0, 1.0, -1.0, 1.0, -1.0)

# 4 足端接触（URDF 顺序 FL, FR, RL, RR -> 左右互换：0<->1, 2<->3）
_FOOT_LR_PERM = (1, 0, 3, 2)


def flip_act_12_lr(actions: torch.Tensor) -> torch.Tensor:
    """对 12 维 SDK 顺序腿关节动作做左右镜像翻转。"""
    device = actions.device
    dtype = actions.dtype
    perm = torch.tensor(_LEG_LR_PERM, device=device, dtype=torch.long)
    sign = torch.tensor(_LEG_LR_SIGN, device=device, dtype=dtype)
    return actions[:, perm] * sign


def _flip_single_frame_53_lr(frame: torch.Tensor) -> torch.Tensor:
    """对单帧 53 维观测做左右镜像翻转：[..., 53]。"""
    out = frame.clone()
    device = frame.device
    dtype = frame.dtype
    perm_12 = torch.tensor(_LEG_LR_PERM, device=device, dtype=torch.long)
    sign_12 = torch.tensor(_LEG_LR_SIGN, device=device, dtype=dtype)

    # [0:3] omega_body: [-wx, +wy, -wz]
    out[..., 0:3] = frame[..., 0:3] * torch.tensor([-1.0, 1.0, -1.0], device=device, dtype=dtype)
    # [3:6] projected_gravity: [+gx, -gy, +gz]
    out[..., 3:6] = frame[..., 3:6] * torch.tensor([1.0, -1.0, 1.0], device=device, dtype=dtype)
    # [6:11] cmd_5d scaled: [+vx, -vy, -wz, +pitch, +height]
    out[..., 6:11] = frame[..., 6:11] * torch.tensor([1.0, -1.0, -1.0, 1.0, 1.0], device=device, dtype=dtype)
    # [11:23] q_leg_rel (12)
    out[..., 11:23] = frame[..., 11:23][..., perm_12] * sign_12
    # [23:35] dq_leg (12)
    out[..., 23:35] = frame[..., 23:35][..., perm_12] * sign_12
    # [35:47] prev_act (12)
    out[..., 35:47] = frame[..., 35:47][..., perm_12] * sign_12
    # [47:53] q_arm (6)
    out[..., 47:53] = frame[..., 47:53] * torch.tensor(_ARM_LR_SIGN, device=device, dtype=dtype)
    # [53:55] gait clock [sin(2*pi*phi), cos(2*pi*phi)]: 左右镜像下相位偏移半周期 -> 双双取反
    if frame.shape[-1] >= 55:
        out[..., 53:55] = -frame[..., 53:55]
    return out


def flip_obs_265_lr(obs_265: torch.Tensor) -> torch.Tensor:
    """对 53x5=265 维 Actor 历史堆栈观测逐帧做左右镜像翻转。"""
    bsz = obs_265.shape[0]
    frames = obs_265.view(bsz, HISTORY_LEN, SINGLE_OBS_DIM)
    flipped = _flip_single_frame_53_lr(frames)
    return flipped.reshape(bsz, HISTORY_LEN * SINGLE_OBS_DIM)


def flip_critic_priv_32_lr(priv_32: torch.Tensor) -> torch.Tensor:
    """对 Critic 32 维特权观测做左右镜像翻转。"""
    out = priv_32.clone()
    device = priv_32.device
    dtype = priv_32.dtype
    perm_12 = torch.tensor(_LEG_LR_PERM, device=device, dtype=torch.long)
    sign_12 = torch.tensor(_LEG_LR_SIGN, device=device, dtype=dtype)
    foot_perm = torch.tensor(_FOOT_LR_PERM, device=device, dtype=torch.long)

    # [0:3] lin_vel_b: [+vx, -vy, +vz]
    out[:, 0:3] = priv_32[:, 0:3] * torch.tensor([1.0, -1.0, 1.0], device=device, dtype=dtype)
    # [3:15] foot_forces (4 x 3): swap left<->right feet, negate fy
    forces = priv_32[:, 3:15].view(-1, 4, 3)[:, foot_perm, :]
    forces = forces * torch.tensor([1.0, -1.0, 1.0], device=device, dtype=dtype)
    out[:, 3:15] = forces.reshape(-1, 12)
    # [15:27] leg torques (12, SDK order)
    out[:, 15:27] = priv_32[:, 15:27][:, perm_12] * sign_12
    # [27:28] base_z: unchanged
    # [28:32] foot_contacts (4): swap left<->right feet
    out[:, 28:32] = priv_32[:, 28:32][:, foot_perm]
    return out


@torch.no_grad()
def compute_symmetric_states(
    env: ManagerBasedRLEnv,
    obs: TensorDict | None = None,
    actions: torch.Tensor | None = None,
):
    """RSL-RL RslRlSymmetryCfg 标准接口：返回原样本 + 左右镜像样本（batch_size * 2）。"""
    _ = env
    if obs is not None:
        batch_size = obs.batch_size[0]
        obs_aug = obs.repeat(2)
        if "policy" in obs.keys():
            obs_aug["policy"][:batch_size] = obs["policy"][:]
            obs_aug["policy"][batch_size:] = flip_obs_265_lr(obs["policy"])
        if "critic" in obs.keys():
            c = obs["critic"]
            obs_aug["critic"][:batch_size] = c[:]
            c_flip = c.clone()
            c_flip[:, : HISTORY_LEN * SINGLE_OBS_DIM] = flip_obs_265_lr(c[:, : HISTORY_LEN * SINGLE_OBS_DIM])
            if c.shape[1] >= HISTORY_LEN * SINGLE_OBS_DIM + 32:
                c_flip[:, HISTORY_LEN * SINGLE_OBS_DIM : HISTORY_LEN * SINGLE_OBS_DIM + 32] = flip_critic_priv_32_lr(
                    c[:, HISTORY_LEN * SINGLE_OBS_DIM : HISTORY_LEN * SINGLE_OBS_DIM + 32]
                )
            obs_aug["critic"][batch_size:] = c_flip
    else:
        obs_aug = None

    if actions is not None:
        batch_size = actions.shape[0]
        actions_aug = torch.zeros(batch_size * 2, actions.shape[1], device=actions.device, dtype=actions.dtype)
        actions_aug[:batch_size] = actions[:]
        actions_aug[batch_size:] = flip_act_12_lr(actions)
    else:
        actions_aug = None

    return obs_aug, actions_aug

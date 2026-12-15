"""ESP32-sized Asymmetric Actor-Critic with RMA/DreamWaQ Online Adaptation Encoder."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
import torch
import torch.nn as nn
from torch.distributions import Normal

from slab_sim.env import ACT_DIM, AUX_TARGET_DIM, CRITIC_OBS_DIM, HIST_LEN, HIST_STRIDE, OBS_DIM, PROPRIO_DIM

HIST_FLAT_DIM = HIST_LEN * PROPRIO_DIM  # 128
LATENT_DIM = 8


@dataclass(frozen=True)
class ArchConfig:
    obs_dim: int = OBS_DIM
    hist_dim: int = HIST_FLAT_DIM
    latent_dim: int = LATENT_DIM
    act_dim: int = ACT_DIM
    critic_obs_dim: int = CRITIC_OBS_DIM
    aux_dim: int = AUX_TARGET_DIM
    enc_h1: int = 48
    enc_h2: int = 16
    act_h1: int = 64
    act_h2: int = 64
    crit_h1: int = 256
    crit_h2: int = 256


def z2_flip_proprio(p: np.ndarray) -> np.ndarray:
    """Apply exact 180-deg pitch Z2 symmetry to a 16D proprio frame (maps inverted -> upright)."""
    # Negate body-X/Z gravity & gyro; swap front <-> back legs, leg vels, wheels, and prev_action
    idx = [0, 1, 2, 3, 4, 5, 7, 6, 9, 8, 11, 10, 13, 12, 15, 14]
    out = p[idx].copy()
    out[[0, 2, 3, 5]] *= -1.0
    return out


def z2_flip_obs_hist(obs: np.ndarray, history: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Map upside-down (obs, history) to canonical right-side-up coordinates via Z2 pitch symmetry."""
    o = obs.copy()
    o[:PROPRIO_DIM] = z2_flip_proprio(o[:PROPRIO_DIM])
    o[17], o[18] = -o[17], -o[18]  # sin/cos(cmd_pitch + pi) = -sin/cos(cmd_pitch)
    o[21], o[22] = o[22], o[21]    # swap cmd_qf <-> cmd_qb
    h = np.stack([z2_flip_proprio(frame) for frame in history.reshape(HIST_LEN, PROPRIO_DIM)], axis=0)
    return o, h.reshape(-1)


def z2_unflip_action(act: np.ndarray) -> np.ndarray:
    """Invert Z2 limb swap on 4D residual action [dq_f, dq_b, tw_f, tw_b]."""
    return np.array([act[1], act[0], act[3], act[2]], dtype=act.dtype)


def _ortho_init(layer: nn.Linear, gain: float = math.sqrt(2.0)) -> nn.Linear:
    nn.init.orthogonal_(layer.weight, gain=gain)
    nn.init.constant_(layer.bias, 0.0)
    return layer


class SlabAdaptivePolicy(nn.Module):
    """Compact neural controller for direct C99 float32 deployment on ESP32 (~53 KB Flash, <1 ms).

    Deployed on ESP32: RMA/DreamWaQ Encoder (128->48->16->8) + Residual Actor (32->64->64->4).
    Training-only heads: Auxiliary Dynamics Head (8->12) + Privileged Critic (42->256->256->1).
    """

    def __init__(self, cfg: ArchConfig | None = None):
        super().__init__()
        self.cfg = cfg or ArchConfig()
        c = self.cfg
        self.enc_fc1 = _ortho_init(nn.Linear(c.hist_dim, c.enc_h1))
        self.enc_fc2 = _ortho_init(nn.Linear(c.enc_h1, c.enc_h2))
        self.enc_out = _ortho_init(nn.Linear(c.enc_h2, c.latent_dim), gain=1.0)
        self.act_fc1 = _ortho_init(nn.Linear(c.obs_dim + c.latent_dim, c.act_h1))
        self.act_fc2 = _ortho_init(nn.Linear(c.act_h1, c.act_h2))
        self.act_mean = _ortho_init(nn.Linear(c.act_h2, c.act_dim), gain=0.01)
        self.log_std = nn.Parameter(torch.full((c.act_dim,), -1.35))
        self.aux_head = _ortho_init(nn.Linear(c.latent_dim, c.aux_dim), gain=1.0)
        self.critic = nn.Sequential(
            _ortho_init(nn.Linear(c.critic_obs_dim, c.crit_h1)), nn.ELU(),
            _ortho_init(nn.Linear(c.crit_h1, c.crit_h2)), nn.ELU(),
            _ortho_init(nn.Linear(c.crit_h2, 1), gain=1.0),
        )
        self.elu = nn.ELU()

    def encode_history(self, history: torch.Tensor) -> torch.Tensor:
        return torch.tanh(self.enc_out(self.elu(self.enc_fc2(self.elu(self.enc_fc1(history))))))

    def actor_forward(self, obs: torch.Tensor, z: torch.Tensor) -> torch.Tensor:
        x = torch.cat([obs, z], dim=-1)
        return torch.tanh(self.act_mean(self.elu(self.act_fc2(self.elu(self.act_fc1(x))))))

    def forward_value(self, critic_obs: torch.Tensor) -> torch.Tensor:
        return self.critic(critic_obs).squeeze(-1)

    @torch.no_grad()
    def act_deterministic(self, obs: np.ndarray, history: np.ndarray, z2_sym: bool = False) -> tuple[np.ndarray, np.ndarray]:
        """Single-step deterministic inference matching ESP32 C99 execution."""
        if z2_sym:
            obs, history = z2_flip_obs_hist(obs, history)
        z = self.encode_history(torch.as_tensor(history, dtype=torch.float32).unsqueeze(0))
        act = self.actor_forward(torch.as_tensor(obs, dtype=torch.float32).unsqueeze(0), z).squeeze(0).numpy()
        return (z2_unflip_action(act) if z2_sym else act), z.squeeze(0).numpy()

    def get_action_and_value(
        self, obs: torch.Tensor, history: torch.Tensor, critic_obs: torch.Tensor, action: torch.Tensor | None = None
    ) -> tuple[torch.Tensor, torch.Tensor, torch.Tensor, torch.Tensor, torch.Tensor]:
        z = self.encode_history(history)
        mean = self.actor_forward(obs, z)
        dist = Normal(mean, torch.exp(torch.clamp(self.log_std, -2.5, 0.3)).expand_as(mean))
        action = dist.sample() if action is None else action
        return action, dist.log_prob(action).sum(-1), dist.entropy().sum(-1), self.forward_value(critic_obs), self.aux_head(z)

    def esp32_stats(self) -> dict[str, int | float]:
        """Exact MAC, parameter, Flash, and SRAM footprint for ESP32 deployment."""
        deploy = (self.enc_fc1, self.enc_fc2, self.enc_out, self.act_fc1, self.act_fc2, self.act_mean)
        params = sum(p.numel() for m in deploy for p in m.parameters())
        macs = sum(m.in_features * m.out_features for m in deploy)
        sram_bytes = (HIST_LEN * HIST_STRIDE * PROPRIO_DIM + self.cfg.hist_dim + 64 + 64 + 32) * 4
        return {
            "deploy_params": params, "deploy_macs": macs,
            "flash_kb": round(params * 4 / 1024.0, 2), "sram_kb": round(sram_bytes / 1024.0, 2),
            "est_esp32_ms": round(macs / 16000.0, 3),  # ~16 MMAC/s conservative on 240 MHz ESP32 FPU
        }

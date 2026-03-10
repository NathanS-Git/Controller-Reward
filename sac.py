"""
Soft Actor-Critic (SAC) for continuous-action robot control.

SAC maximises a trade-off between expected return and policy entropy,
making it naturally exploration-efficient and robust to hyperparameter
choices — much better suited to continuous joint control than DQN.

Key design choices
──────────────────
• Gaussian Actor with tanh squashing → actions guaranteed in (−1, 1)
• Twin Q-Critics (clipped double-Q) to suppress value overestimation
• Automatic entropy tuning: α is learned so entropy ≈ −|action_dim|
• Soft target network updates (τ = 0.005)
• Huber loss on critics for stability against large early-training errors

Reference: Haarnoja et al., "Soft Actor-Critic: Off-Policy Maximum Entropy
Deep Reinforcement Learning with a Stochastic Actor", ICML 2018.
"""

from __future__ import annotations

import random
from collections import deque

import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F
import torch.optim as optim


# =========================================================================== #
#  Actor                                                                       #
# =========================================================================== #

class GaussianActor(nn.Module):
    """
    Diagonal Gaussian policy with tanh squashing.

    Outputs actions in (−1, 1)^action_dim.  Caller scales to joint limits.
    """

    LOG_STD_MIN = -5
    LOG_STD_MAX =  2

    def __init__(self, obs_dim: int, action_dim: int, hidden: int = 256):
        super().__init__()
        self.net = nn.Sequential(
            nn.Linear(obs_dim, hidden),
            nn.LayerNorm(hidden),
            nn.ReLU(),
            nn.Linear(hidden, hidden),
            nn.LayerNorm(hidden),
            nn.ReLU(),
        )
        self.mean_head    = nn.Linear(hidden, action_dim)
        self.log_std_head = nn.Linear(hidden, action_dim)

    def forward(self, obs: torch.Tensor) -> tuple[torch.Tensor, torch.Tensor]:
        x       = self.net(obs)
        mean    = self.mean_head(x)
        log_std = self.log_std_head(x).clamp(self.LOG_STD_MIN, self.LOG_STD_MAX)
        return mean, log_std

    def sample(
        self,
        obs: torch.Tensor,
        deterministic: bool = False,
    ) -> tuple[torch.Tensor, torch.Tensor | None]:
        """
        Returns
        -------
        action   : (batch, action_dim) — tanh-squashed, in (−1, 1)
        log_prob : (batch, 1)          — log π(a|s), or None if deterministic
        """
        mean, log_std = self.forward(obs)

        if deterministic:
            return torch.tanh(mean), None

        std    = log_std.exp()
        normal = torch.distributions.Normal(mean, std)
        u      = normal.rsample()           # reparameterised sample
        action = torch.tanh(u)

        # Log-prob with change-of-variables correction for tanh
        # log π(a|s) = log N(u; μ, σ) − Σ log(1 − tanh²(u))
        log_prob = (
            normal.log_prob(u)
            - torch.log(1.0 - action.pow(2) + 1e-6)
        ).sum(dim=-1, keepdim=True)

        return action, log_prob


# =========================================================================== #
#  Twin Critics                                                                #
# =========================================================================== #

class TwinCritic(nn.Module):
    """Two independent Q-networks.  Training uses min(Q1, Q2) as the target."""

    def __init__(self, obs_dim: int, action_dim: int, hidden: int = 256):
        super().__init__()
        in_dim = obs_dim + action_dim

        def _mlp():
            return nn.Sequential(
                nn.Linear(in_dim, hidden), nn.ReLU(),
                nn.Linear(hidden, hidden), nn.ReLU(),
                nn.Linear(hidden, 1),
            )

        self.q1 = _mlp()
        self.q2 = _mlp()

    def forward(
        self, obs: torch.Tensor, action: torch.Tensor
    ) -> tuple[torch.Tensor, torch.Tensor]:
        x = torch.cat([obs, action], dim=-1)
        return self.q1(x), self.q2(x)

    def q1_value(self, obs: torch.Tensor, action: torch.Tensor) -> torch.Tensor:
        return self.q1(torch.cat([obs, action], dim=-1))


# =========================================================================== #
#  Replay buffer                                                               #
# =========================================================================== #

class ReplayBuffer:
    """Fixed-capacity circular experience replay buffer (CPU RAM)."""

    def __init__(self, capacity: int = 1_000_000):
        self.buf = deque(maxlen=capacity)

    def push(
        self,
        obs:      np.ndarray,
        action:   np.ndarray,
        reward:   float,
        next_obs: np.ndarray,
        done:     bool,
    ):
        self.buf.append((
            np.asarray(obs,      dtype=np.float32),
            np.asarray(action,   dtype=np.float32),
            float(reward),
            np.asarray(next_obs, dtype=np.float32),
            float(done),
        ))

    def push_batch(
        self,
        obs:      np.ndarray,   # (B, obs_dim)
        action:   np.ndarray,   # (B, action_dim)
        reward:   np.ndarray,   # (B,)
        next_obs: np.ndarray,   # (B, obs_dim)
        done:     np.ndarray,   # (B,)
    ):
        """Efficiently push a full batch of transitions."""
        for i in range(len(reward)):
            self.push(obs[i], action[i], reward[i], next_obs[i], done[i])

    def sample(self, batch_size: int) -> tuple:
        batch = random.sample(self.buf, batch_size)
        obs, action, reward, next_obs, done = zip(*batch)
        return (
            torch.FloatTensor(np.array(obs)),
            torch.FloatTensor(np.array(action)),
            torch.FloatTensor(np.array(reward)).unsqueeze(-1),
            torch.FloatTensor(np.array(next_obs)),
            torch.FloatTensor(np.array(done)).unsqueeze(-1),
        )

    def __len__(self) -> int:
        return len(self.buf)


# =========================================================================== #
#  SAC Agent                                                                   #
# =========================================================================== #

class SACAgent:
    """
    Full SAC agent: actor + twin critics + auto-entropy tuning.

    All networks live on `device`.  The replay buffer lives on CPU RAM.
    """

    def __init__(
        self,
        obs_dim:         int,
        action_dim:      int,
        lr:              float = 3e-4,
        gamma:           float = 0.99,
        tau:             float = 0.005,
        batch_size:      int   = 256,
        buffer_capacity: int   = 1_000_000,
        hidden:          int   = 256,
        device:          str   = 'auto',
    ):
        if device == 'auto':
            self.device = torch.device('cuda' if torch.cuda.is_available() else 'cpu')
        else:
            self.device = torch.device(device)

        self.obs_dim    = obs_dim
        self.action_dim = action_dim
        self.gamma      = gamma
        self.tau        = tau
        self.batch_size = batch_size
        self.updates    = 0

        # Networks
        self.actor  = GaussianActor(obs_dim, action_dim, hidden).to(self.device)
        self.critic = TwinCritic(obs_dim, action_dim, hidden).to(self.device)
        self.target_critic = TwinCritic(obs_dim, action_dim, hidden).to(self.device)
        self.target_critic.load_state_dict(self.critic.state_dict())
        self.target_critic.eval()

        # Optimisers
        self.actor_optim  = optim.Adam(self.actor.parameters(),  lr=lr)
        self.critic_optim = optim.Adam(self.critic.parameters(), lr=lr)

        # Automatic entropy tuning
        # Target entropy heuristic: −|action_dim| (one nit per action dimension)
        self.target_entropy = float(-action_dim)
        self.log_alpha = torch.zeros(1, requires_grad=True, device=self.device)
        self.alpha      = self.log_alpha.exp().item()
        self.alpha_optim = optim.Adam([self.log_alpha], lr=lr)

        self.buffer = ReplayBuffer(buffer_capacity)

    # ----------------------------------------------------------------- acting
    @torch.no_grad()
    def act(self, obs: np.ndarray, deterministic: bool = False) -> np.ndarray:
        """Return action array in [-1, 1] for a single observation."""
        obs_t = torch.FloatTensor(obs).unsqueeze(0).to(self.device)
        action, _ = self.actor.sample(obs_t, deterministic=deterministic)
        return action.squeeze(0).cpu().numpy()

    @torch.no_grad()
    def act_batch(
        self, obs: torch.Tensor, deterministic: bool = False
    ) -> tuple[torch.Tensor, torch.Tensor | None]:
        """Return (action, log_prob) tensors for a batch already on device."""
        return self.actor.sample(obs, deterministic=deterministic)

    # --------------------------------------------------------------- learning
    def update(self) -> dict[str, float] | None:
        """
        One gradient step on critic, actor, and alpha.
        Returns a dict of scalar losses, or None if the buffer is too small.
        """
        if len(self.buffer) < self.batch_size:
            return None

        obs, action, reward, next_obs, done = self.buffer.sample(self.batch_size)
        obs      = obs.to(self.device)
        action   = action.to(self.device)
        reward   = reward.to(self.device)
        next_obs = next_obs.to(self.device)
        done     = done.to(self.device)

        # ── Critic update ─────────────────────────────────────────────────
        with torch.no_grad():
            next_action, next_log_pi = self.actor.sample(next_obs)
            q1_next, q2_next = self.target_critic(next_obs, next_action)
            q_next   = torch.min(q1_next, q2_next) - self.alpha * next_log_pi
            q_target = reward + self.gamma * (1.0 - done) * q_next

        q1, q2 = self.critic(obs, action)
        critic_loss = F.huber_loss(q1, q_target) + F.huber_loss(q2, q_target)

        self.critic_optim.zero_grad()
        critic_loss.backward()
        nn.utils.clip_grad_norm_(self.critic.parameters(), 10.0)
        self.critic_optim.step()

        # ── Actor update ──────────────────────────────────────────────────
        # Freeze critics to avoid wasted gradient computation during actor step
        for p in self.critic.parameters():
            p.requires_grad_(False)

        new_action, log_pi = self.actor.sample(obs)
        q1_new, q2_new = self.critic(obs, new_action)
        actor_loss = (self.alpha * log_pi - torch.min(q1_new, q2_new)).mean()

        self.actor_optim.zero_grad()
        actor_loss.backward()
        nn.utils.clip_grad_norm_(self.actor.parameters(), 10.0)
        self.actor_optim.step()

        for p in self.critic.parameters():
            p.requires_grad_(True)

        # ── Alpha (entropy coefficient) update ────────────────────────────
        alpha_loss = -(self.log_alpha * (log_pi + self.target_entropy).detach()).mean()

        self.alpha_optim.zero_grad()
        alpha_loss.backward()
        self.alpha_optim.step()
        self.alpha = float(self.log_alpha.exp().item())

        # ── Soft-update target critic ─────────────────────────────────────
        for p, pt in zip(self.critic.parameters(), self.target_critic.parameters()):
            pt.data.lerp_(p.data, self.tau)

        self.updates += 1
        return {
            'critic': float(critic_loss.item()),
            'actor':  float(actor_loss.item()),
            'alpha':  float(alpha_loss.item()),
            'alpha_val': self.alpha,
        }

    # ------------------------------------------------- behavioral cloning
    def bc_update(self, obs: torch.Tensor, expert_action: torch.Tensor) -> float:
        """
        One supervised step: push actor mean toward expert_action.

        obs           : (batch, obs_dim)  — already on device, already normalised
        expert_action : (batch, action_dim) — tanh-squashed actions in (−1, 1)
        """
        mean, _ = self.actor.forward(obs)
        pred = torch.tanh(mean)           # deterministic actor output
        bc_loss = F.mse_loss(pred, expert_action)

        self.actor_optim.zero_grad()
        bc_loss.backward()
        nn.utils.clip_grad_norm_(self.actor.parameters(), 10.0)
        self.actor_optim.step()
        return float(bc_loss.item())

    # ---------------------------------------------------------- persistence
    def save(self, path: str, total_trans: int = 0):
        torch.save({
            'actor':         self.actor.state_dict(),
            'critic':        self.critic.state_dict(),
            'target_critic': self.target_critic.state_dict(),
            'actor_optim':   self.actor_optim.state_dict(),
            'critic_optim':  self.critic_optim.state_dict(),
            'log_alpha':     self.log_alpha.data,
            'alpha_optim':   self.alpha_optim.state_dict(),
            'updates':       self.updates,
            'total_trans':   total_trans,
        }, path)
        print(f'[SAC] Saved  → {path}')

    def load(self, path: str) -> int:
        """Load checkpoint. Returns total_trans so the training loop can resume."""
        ckpt = torch.load(path, map_location=self.device, weights_only=True)
        self.actor.load_state_dict(ckpt['actor'])
        self.critic.load_state_dict(ckpt['critic'])
        self.target_critic.load_state_dict(ckpt['target_critic'])
        self.actor_optim.load_state_dict(ckpt['actor_optim'])
        self.critic_optim.load_state_dict(ckpt['critic_optim'])
        self.log_alpha.data.copy_(ckpt['log_alpha'])
        self.alpha = float(self.log_alpha.exp().item())
        self.alpha_optim.load_state_dict(ckpt['alpha_optim'])
        self.updates = ckpt.get('updates', 0)
        total_trans = ckpt.get('total_trans', 0)
        print(f'[SAC] Loaded ← {path}  ({total_trans:,} transitions, update #{self.updates})')
        return total_trans

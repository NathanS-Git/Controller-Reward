"""
Branching Dueling Double DQN (BDQ) for continuous-joint robot control.

Instead of one Q-head over an exponentially large joint-combination space,
each joint gets its own advantage head while all heads share a common trunk
and a single state-value head.  This keeps the network tractable even with
20 joints × 7 discrete levels = 140 Q-values per forward pass.

Reference:
    Tavakoli et al., "Action Branching Architectures for Deep Reinforcement
    Learning", AAAI 2018.  https://arxiv.org/abs/1711.08946
"""

from __future__ import annotations

import random
from collections import deque

import numpy as np
import torch
import torch.nn as nn
import torch.optim as optim


# =========================================================================== #
#  Network                                                                     #
# =========================================================================== #

class BranchingDQN(nn.Module):
    """
    Architecture
    ─────────────
    obs → [Trunk: Linear → LayerNorm → ReLU, ×2] → features
                                                 ├→ Value head → V(s)  [1]
                                                 └→ Adv head ×n_joints → A(s,·) [n_actions each]

    Q(s,a_j) = V(s) + A_j(s,a_j) − mean_{a'} A_j(s,a')     (dueling)
    """

    def __init__(
        self,
        obs_dim:  int,
        n_joints: int,
        n_actions: int,
        hidden:   int = 256,
    ):
        super().__init__()
        self.n_joints  = n_joints
        self.n_actions = n_actions

        half = hidden // 2
        qtr  = hidden // 4

        # Shared trunk
        self.trunk = nn.Sequential(
            nn.Linear(obs_dim, hidden),
            nn.LayerNorm(hidden),
            nn.ReLU(),
            nn.Linear(hidden, hidden),
            nn.LayerNorm(hidden),
            nn.ReLU(),
            nn.Linear(hidden, half),
            nn.ReLU(),
        )

        # Shared state-value stream
        self.value_head = nn.Sequential(
            nn.Linear(half, qtr),
            nn.ReLU(),
            nn.Linear(qtr, 1),
        )

        # Per-joint advantage streams
        self.adv_heads = nn.ModuleList([
            nn.Sequential(
                nn.Linear(half, qtr),
                nn.ReLU(),
                nn.Linear(qtr, n_actions),
            )
            for _ in range(n_joints)
        ])

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        """
        x  : [batch, obs_dim]
        out: [batch, n_joints, n_actions]
        """
        feats  = self.trunk(x)                                           # [B, half]
        value  = self.value_head(feats)                                  # [B, 1]
        advs   = torch.stack([h(feats) for h in self.adv_heads], dim=1) # [B, J, A]
        q      = value.unsqueeze(1) + advs - advs.mean(dim=-1, keepdim=True)
        return q                                                         # [B, J, A]

    @torch.no_grad()
    def act(self, obs: torch.Tensor, epsilon: float = 0.0) -> np.ndarray:
        """
        Epsilon-greedy action selection.
        obs     : [obs_dim] or [1, obs_dim]
        returns : int ndarray of shape (n_joints,)
        """
        if random.random() < epsilon:
            return np.random.randint(0, self.n_actions, size=self.n_joints)

        if obs.dim() == 1:
            obs = obs.unsqueeze(0)

        q = self.forward(obs)               # [1, n_joints, n_actions]
        return q.squeeze(0).argmax(dim=-1).cpu().numpy()


# =========================================================================== #
#  Replay buffer                                                               #
# =========================================================================== #

class ReplayBuffer:
    """Fixed-capacity circular experience replay buffer."""

    def __init__(self, capacity: int = 150_000):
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
            np.asarray(action,   dtype=np.int64),
            float(reward),
            np.asarray(next_obs, dtype=np.float32),
            float(done),
        ))

    def sample(self, batch_size: int):
        batch = random.sample(self.buf, batch_size)
        obs, action, reward, next_obs, done = zip(*batch)
        return (
            torch.FloatTensor(np.array(obs)),
            torch.LongTensor(np.array(action)),
            torch.FloatTensor(np.array(reward)),
            torch.FloatTensor(np.array(next_obs)),
            torch.FloatTensor(np.array(done)),
        )

    def __len__(self) -> int:
        return len(self.buf)


# =========================================================================== #
#  Agent                                                                       #
# =========================================================================== #

class DQNAgent:
    """
    Branching Double DQN agent.

    Key design choices
    ──────────────────
    • Double DQN  : online net selects next action, target net evaluates it
                    → reduces Q-value overestimation.
    • Soft updates : target network parameters are a running EMA of the online
                    net (controlled by τ), avoiding instability from hard copies.
    • Huber loss  : less sensitive to large TD errors than plain MSE.
    • Grad clipping: prevents exploding gradients early in training.
    """

    def __init__(
        self,
        obs_dim:         int,
        n_joints:        int,
        n_actions:       int,
        lr:              float = 3e-4,
        gamma:           float = 0.99,
        tau:             float = 0.005,
        batch_size:      int   = 256,
        buffer_capacity: int   = 150_000,
        device:          str   = 'auto',
    ):
        if device == 'auto':
            self.device = torch.device('cuda' if torch.cuda.is_available() else 'cpu')
        else:
            self.device = torch.device(device)

        self.n_joints  = n_joints
        self.n_actions = n_actions
        self.gamma      = gamma
        self.tau        = tau
        self.batch_size = batch_size
        self.updates    = 0

        # Two networks: online (trained) and target (frozen EMA copy)
        self.online = BranchingDQN(obs_dim, n_joints, n_actions).to(self.device)
        self.target = BranchingDQN(obs_dim, n_joints, n_actions).to(self.device)
        self.target.load_state_dict(self.online.state_dict())
        self.target.eval()

        self.optimizer = optim.Adam(self.online.parameters(), lr=lr)
        self.buffer    = ReplayBuffer(buffer_capacity)

    # ----------------------------------------------------------------- acting
    def act(self, obs: np.ndarray, epsilon: float = 0.0) -> np.ndarray:
        t = torch.FloatTensor(obs).to(self.device)
        return self.online.act(t, epsilon)

    # --------------------------------------------------------------- learning
    def update(self) -> float | None:
        """One gradient step. Returns loss, or None if buffer is too small."""
        if len(self.buffer) < self.batch_size:
            return None

        obs, actions, rewards, next_obs, dones = self.buffer.sample(self.batch_size)
        obs      = obs.to(self.device)
        actions  = actions.to(self.device)
        rewards  = rewards.to(self.device)
        next_obs = next_obs.to(self.device)
        dones    = dones.to(self.device)

        # Q-values for actions actually taken  →  [B, J]
        q_online = self.online(obs)                                        # [B, J, A]
        q_taken  = q_online.gather(-1, actions.unsqueeze(-1)).squeeze(-1)  # [B, J]

        # Double DQN target
        with torch.no_grad():
            # Online net picks best next action per joint
            next_acts = self.online(next_obs).argmax(dim=-1, keepdim=True) # [B, J, 1]
            # Target net evaluates that action
            q_tgt_next = self.target(next_obs).gather(-1, next_acts).squeeze(-1)  # [B, J]
            # Bellman backup  (broadcast scalar reward/done over joints)
            q_target = (rewards.unsqueeze(-1)
                        + self.gamma * q_tgt_next * (1.0 - dones.unsqueeze(-1)))

        loss = nn.functional.huber_loss(q_taken, q_target)

        self.optimizer.zero_grad()
        loss.backward()
        nn.utils.clip_grad_norm_(self.online.parameters(), 10.0)
        self.optimizer.step()

        # Soft-update target network: θ_target ← τ·θ_online + (1−τ)·θ_target
        for p_o, p_t in zip(self.online.parameters(), self.target.parameters()):
            p_t.data.lerp_(p_o.data, self.tau)

        self.updates += 1
        return float(loss.item())

    # ---------------------------------------------------------- persistence
    def save(self, path: str):
        torch.save({
            'online':    self.online.state_dict(),
            'target':    self.target.state_dict(),
            'optimizer': self.optimizer.state_dict(),
            'updates':   self.updates,
        }, path)
        print(f'[DQN] Saved  → {path}')

    def load(self, path: str):
        ckpt = torch.load(path, map_location=self.device, weights_only=True)
        self.online.load_state_dict(ckpt['online'])
        self.target.load_state_dict(ckpt['target'])
        self.optimizer.load_state_dict(ckpt['optimizer'])
        self.updates = ckpt.get('updates', 0)
        print(f'[DQN] Loaded ← {path}  (update #{self.updates})')

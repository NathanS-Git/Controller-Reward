"""
train_sac.py — GPU-accelerated SAC training with MuJoCo MJX.

Architecture
────────────
• MJX (JAX) runs N_ENVS parallel physics simulations on the GPU.
• SAC (PyTorch) trains actor + twin critics on the same GPU.
• JAX arrays → numpy → PyTorch for data transfer (minimal overhead at these sizes).
• Automatic episode reset is handled inside the vmapped step function,
  keeping array shapes static for maximum JAX/XLA efficiency.

Typical throughput on RTX 4070 Super with N_ENVS = 1024:
  ~500 k–1 M environment steps / second (after JIT warm-up)

Usage
─────
    python train_sac.py                     # fresh run
    python train_sac.py --resume checkpoints/model_ep050000.pt
    python train_sac.py --envs 2048         # more parallel envs (needs VRAM)
"""

from __future__ import annotations

import argparse
import os
import time
import warnings

# MJX uses jp.finfo(float).max (float64) as a collision-distance sentinel but
# operates in float32, causing a harmless overflow on cast.  Suppress it.
warnings.filterwarnings(
    'ignore',
    message='overflow encountered in cast',
    category=RuntimeWarning,
)

import jax
import jax.numpy as jnp
import numpy as np
import torch

# ── JAX persistent XLA compilation cache ────────────────────────────────────
# First-run JIT compilation of 1024 vmapped MJX environments can take several
# minutes.  With the cache enabled, compiled kernels are written to disk and
# reused on every subsequent run (near-instant warm-up).
_CACHE_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), '.jax_cache')
jax.config.update('jax_compilation_cache_dir', _CACHE_DIR)
jax.config.update('jax_persistent_cache_min_compile_time_secs', 5.0)
# ─────────────────────────────────────────────────────────────────────────────

from mjx_env import (
    EnvState, N_JOINTS, N_LEG_JOINTS,
    MIN_HEIGHT,
    v_reset, v_step_autoreset,
)
from sac import SACAgent

# ─────────────────────────────── hyperparameters ────────────────────────────
N_ENVS           = 1024       # parallel environments on GPU
MAX_TRANSITIONS  = 50_000_000 # total env steps before stopping
WARMUP_TRANS     = 10_000     # transitions collected before gradient updates
UPDATE_FREQ      = 4          # SAC gradient steps per rollout step
BATCH_SIZE       = 512        # SAC minibatch size (larger = better GPU util.)
BUFFER_CAPACITY  = 1_000_000  # replay buffer size (CPU RAM)

LR               = 3e-4
GAMMA            = 0.99
TAU              = 0.005
HIDDEN           = 256

LOG_EVERY        = 50_000     # transitions between console log lines
SAVE_EVERY       = 500_000    # transitions between checkpoint saves
SAVE_DIR         = 'checkpoints'
# ─────────────────────────────────────────────────────────────────────────────

OBS_DIM    = 54
ACTION_DIM = N_LEG_JOINTS   # 12 — policy controls leg joints only; upper body locked


def _latest_checkpoint(save_dir: str) -> str | None:
    """Return the path of the most recent checkpoint, or None if none exist."""
    import glob
    candidates = glob.glob(os.path.join(save_dir, 'model_ep*k.pt'))
    return max(candidates, default=None)


def train(resume_path: str | None = None, n_envs: int = N_ENVS):
    os.makedirs(SAVE_DIR, exist_ok=True)

    # ── SAC agent (PyTorch, GPU) ─────────────────────────────────────────────
    agent = SACAgent(
        obs_dim         = OBS_DIM,
        action_dim      = ACTION_DIM,
        lr              = LR,
        gamma           = GAMMA,
        tau             = TAU,
        batch_size      = BATCH_SIZE,
        buffer_capacity = BUFFER_CAPACITY,
        hidden          = HIDDEN,
    )
    device = agent.device

    # Auto-resume from the latest checkpoint if no explicit path was given
    if resume_path is None:
        resume_path = _latest_checkpoint(SAVE_DIR)
        if resume_path:
            print(f'Auto-resuming from latest checkpoint: {resume_path}')

    total_trans = 0
    if resume_path and os.path.exists(resume_path):
        total_trans = agent.load(resume_path)
        # Old checkpoints didn't store total_trans — recover it from the filename.
        if total_trans == 0:
            import re
            m = re.search(r'model_ep(\d+)k\.pt$', os.path.basename(resume_path))
            if m:
                total_trans = int(m.group(1)) * 1000
                print(f'[SAC] Recovered total_trans={total_trans:,} from filename')

    # ── MJX environments (JAX, GPU) ──────────────────────────────────────────
    rng  = jax.random.PRNGKey(42)
    rng, *init_rngs = jax.random.split(rng, n_envs + 1)
    init_rngs_jax   = jnp.stack(init_rngs)

    print('Initialising environments and compiling JAX functions …')
    t0 = time.perf_counter()
    states, obs_jax = v_reset(init_rngs_jax)
    # Trigger JIT compile for the step function
    dummy_actions = jnp.zeros((n_envs, ACTION_DIM))
    dummy_rngs    = jax.random.split(rng, n_envs)
    _ = v_step_autoreset(states, dummy_actions, dummy_rngs)
    compile_time  = time.perf_counter() - t0
    print(f'JIT compile done in {compile_time:.1f} s')

    # Re-initialise cleanly after the dummy step
    rng, *init_rngs = jax.random.split(rng, n_envs + 1)
    states, obs_jax = v_reset(jnp.stack(init_rngs))
    obs_np = np.array(obs_jax)

    # ── Logging state ────────────────────────────────────────────────────────
    print('─' * 72)
    print(f'Device        : {device}')
    print(f'Environments  : {n_envs}')
    print(f'Actor params  : {sum(p.numel() for p in agent.actor.parameters()):,}')
    print(f'Critic params : {sum(p.numel() for p in agent.critic.parameters()):,}')
    print(f'Buffer cap    : {BUFFER_CAPACITY:,}')
    print('─' * 72)

    ep_returns   = np.zeros(n_envs, dtype=np.float32)
    finished_eps : list[float] = []
    # total_trans already set by checkpoint load (or 0 for a fresh run)
    last_log_at  = total_trans
    last_save_at = total_trans
    rollout_step      = 0
    trans_at_start    = total_trans   # offset for sps calculation after resume
    t_start           = time.perf_counter()

    while total_trans < MAX_TRANSITIONS:
        # ── Collect one rollout step (all N envs, one control step each) ─────
        obs_t = torch.FloatTensor(obs_np).to(device)   # (n_envs, 54)

        with torch.no_grad():
            actions_t, _ = agent.actor.sample(obs_t)   # (n_envs, 20) in (−1,1)

        actions_np  = actions_t.cpu().numpy()
        actions_jax = jnp.array(actions_np)

        rng, *step_rngs = jax.random.split(rng, n_envs + 1)
        step_rngs_jax   = jnp.stack(step_rngs)

        states, next_obs_jax, rewards_jax, dones_jax = v_step_autoreset(
            states, actions_jax, step_rngs_jax)

        next_obs_np = np.array(next_obs_jax)
        rewards_np  = np.array(rewards_jax)
        dones_np    = np.array(dones_jax, dtype=bool)

        # ── Push to replay buffer ─────────────────────────────────────────────
        agent.buffer.push_batch(obs_np, actions_np, rewards_np, next_obs_np, dones_np)

        # ── Episode-return tracking ───────────────────────────────────────────
        ep_returns += rewards_np
        for i in np.where(dones_np)[0]:
            finished_eps.append(float(ep_returns[i]))
            ep_returns[i] = 0.0

        obs_np     = next_obs_np
        total_trans += n_envs
        rollout_step += 1

        # ── SAC updates ───────────────────────────────────────────────────────
        if total_trans >= WARMUP_TRANS:
            for _ in range(UPDATE_FREQ):
                agent.update()

        # ── Logging ───────────────────────────────────────────────────────────
        if total_trans - last_log_at >= LOG_EVERY:
            elapsed = time.perf_counter() - t_start
            sps     = (total_trans - trans_at_start) / elapsed   # steps/s since start
            n_eps   = len(finished_eps)
            if finished_eps:
                mean_ret = np.mean(finished_eps[-max(n_eps, 1):])
                min_ret  = np.min(finished_eps[-max(n_eps, 1):])
                max_ret  = np.max(finished_eps[-max(n_eps, 1):])
            else:
                mean_ret = min_ret = max_ret = float('nan')

            print(
                f'Trans {total_trans:10,d} | '
                f'{sps/1000:6.1f}k sps | '
                f'Eps {n_eps:6d} | '
                f'Ret {mean_ret:8.1f} '
                f'[{min_ret:.0f}, {max_ret:.0f}] | '
                f'α {agent.alpha:.4f}'
            )
            finished_eps.clear()
            last_log_at = total_trans

        # ── Checkpointing ─────────────────────────────────────────────────────
        if total_trans - last_save_at >= SAVE_EVERY:
            path = os.path.join(SAVE_DIR, f'model_ep{total_trans // 1000:06d}k.pt')
            agent.save(path, total_trans=total_trans)
            last_save_at = total_trans

    agent.save(os.path.join(SAVE_DIR, 'model_final.pt'), total_trans=total_trans)
    print(f'\nTraining complete — {total_trans:,} transitions in '
          f'{time.perf_counter() - t_start:.0f} s.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--resume', type=str,  default=None,
                        help='Checkpoint path to resume from')
    parser.add_argument('--envs',   type=int,  default=N_ENVS,
                        help='Number of parallel MJX environments')
    args = parser.parse_args()
    train(resume_path=args.resume, n_envs=args.envs)

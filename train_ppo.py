"""
train_ppo.py — Official Brax PPO pipeline for mujoco_playground's Op3Joystick.

Follows the same setup as the playground's own train_jax_ppo.py but with a
simpler interface (argparse instead of absl flags) and a predictable checkpoint
layout under checkpoints_ppo/.

Official hyperparameters (from locomotion_params.brax_ppo_config):
  num_timesteps : 100_000_000
  num_envs      : 8192
  unroll_length : 20
  num_minibatches: 32
  learning_rate : 3e-4
  entropy_cost  : 0.01
  discounting   : 0.97
  Policy net    : [128, 128, 128, 128]
  Value net     : [256, 256, 256, 256, 256]
  normalize_obs : True

Usage
─────
    python train_ppo.py                                # 100M steps, full config
    python train_ppo.py --steps 200000000              # 200M steps
    python train_ppo.py --envs 2048                    # fewer envs (less VRAM)
    python train_ppo.py --resume checkpoints_ppo/100000000   # resume from step
"""

from __future__ import annotations

import argparse
import os
import time
import warnings

warnings.filterwarnings('ignore', category=RuntimeWarning, module='jax')
warnings.filterwarnings('ignore', category=DeprecationWarning, module='jax')

# XLA flags that match the official training script
import os as _os
_xla = _os.environ.get('XLA_FLAGS', '')
_xla += ' --xla_gpu_triton_gemm_any=True'
_os.environ['XLA_FLAGS'] = _xla
_os.environ.setdefault('XLA_PYTHON_CLIENT_PREALLOCATE', 'false')
_os.environ.setdefault('MUJOCO_GL', 'egl')

import functools
import jax
import jax.numpy as jnp

from brax.training.agents.ppo import networks as ppo_networks
from brax.training.agents.ppo import train as ppo
from mujoco_playground import registry
from mujoco_playground import wrapper
from mujoco_playground.config import locomotion_params

# ─────────────────────────────── settings ───────────────────────────────────
ENV_NAME  = 'Op3Joystick'
SAVE_DIR  = 'checkpoints_ppo'

# Memory: default nconmax=131072 per env would OOM with 8192 envs.
# OP3 only contacts the floor through 4 foot geoms → 16 slots is plenty.
NCONMAX_OVERRIDE = 16
NJMAX_OVERRIDE   = 64
# ─────────────────────────────────────────────────────────────────────────────


def _latest_checkpoint(save_dir: str) -> str | None:
    """Return path to the highest-numbered checkpoint subdirectory."""
    if not os.path.isdir(save_dir):
        return None
    subdirs = [
        d for d in os.listdir(save_dir)
        if os.path.isdir(os.path.join(save_dir, d)) and d.isdigit()
    ]
    if not subdirs:
        return None
    latest = max(subdirs, key=int)
    return os.path.join(save_dir, latest)


def train(
    num_steps: int,
    num_envs: int,
    resume_path: str | None,
    seed: int,
) -> None:
    abs_save_dir = os.path.abspath(SAVE_DIR)
    os.makedirs(abs_save_dir, exist_ok=True)

    # ── Load default OP3 PPO config ──────────────────────────────────────────
    ppo_params = locomotion_params.brax_ppo_config(ENV_NAME, 'jax')

    # Override step count and env count from CLI
    ppo_params.num_timesteps = num_steps
    ppo_params.num_envs      = num_envs

    # ── Load environment with memory-safe contact limits ─────────────────────
    env_cfg = registry.get_default_config(ENV_NAME)
    cfg_overrides = {'nconmax': NCONMAX_OVERRIDE, 'njmax': NJMAX_OVERRIDE}

    env      = registry.load(ENV_NAME, config=env_cfg, config_overrides=cfg_overrides)
    eval_env = registry.load(ENV_NAME, config=env_cfg, config_overrides=cfg_overrides)

    # ── Auto-resume ──────────────────────────────────────────────────────────
    if resume_path is None:
        resume_path = _latest_checkpoint(abs_save_dir)
        if resume_path:
            print(f'Auto-resuming from: {resume_path}')
    if resume_path:
        resume_path = os.path.abspath(resume_path)
        print(f'Restoring checkpoint: {resume_path}')

    # ── Network factory ──────────────────────────────────────────────────────
    network_factory = functools.partial(
        ppo_networks.make_ppo_networks,
        **ppo_params.network_factory,
    )

    # ── Progress callback ────────────────────────────────────────────────────
    t0       = time.monotonic()
    t_first  = [None]   # time of first callback (after JIT compile)

    def progress(num_steps_done: int, metrics: dict) -> None:
        now = time.monotonic()
        if t_first[0] is None:
            t_first[0] = now
            print(f'JIT compile done in {now - t0:.1f} s')

        elapsed   = now - t_first[0]
        reward    = metrics.get('eval/episode_reward', float('nan'))
        ep_len    = metrics.get('eval/episode_length', float('nan'))
        sps_total = num_steps_done / max(now - t0, 1e-6)

        print(
            f'Steps {num_steps_done:12,d} | '
            f'{sps_total/1000:7.1f}k sps | '
            f'Reward {reward:8.3f} | '
            f'EpLen {ep_len:7.1f} | '
            f'Elapsed {elapsed/60:5.1f} min'
        )

    # ── Build training params dict (exclude non-serialisable keys) ───────────
    training_params = {
        k: v for k, v in dict(ppo_params).items()
        if k not in ('network_factory', 'num_envs')
    }

    print('─' * 72)
    print(f'Environment   : {ENV_NAME}')
    print(f'Steps         : {num_steps:,}')
    print(f'Envs (train)  : {num_envs:,}')
    print(f'Eval envs     : {ppo_params.get("num_eval_envs", 128):,}')
    print(f'Unroll length : {ppo_params.unroll_length}')
    print(f'Minibatches   : {ppo_params.num_minibatches}')
    print(f'Learning rate : {ppo_params.learning_rate}')
    print(f'Save dir      : {os.path.abspath(SAVE_DIR)}')
    print('─' * 72)

    train_fn = functools.partial(
        ppo.train,
        **training_params,
        num_envs=num_envs,
        network_factory=network_factory,
        seed=seed,
        restore_checkpoint_path=resume_path,
        save_checkpoint_path=abs_save_dir,
        wrap_env_fn=wrapper.wrap_for_brax_training,
        num_eval_envs=ppo_params.get('num_eval_envs', 128),
    )

    t_start = time.monotonic()
    make_inference_fn, params, _ = train_fn(
        environment=env,
        progress_fn=progress,
        eval_env=eval_env,
    )

    total_time = time.monotonic() - t_start
    print(f'\nTraining complete in {total_time/60:.1f} min.')
    print(f'Checkpoints saved under: {abs_save_dir}/')


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--steps',  type=int,   default=100_000_000,
                        help='Total training timesteps (default: 100M)')
    parser.add_argument('--envs',   type=int,   default=8192,
                        help='Parallel training environments (default: 8192; '
                             'reduce to 2048 or 1024 if VRAM is limited)')
    parser.add_argument('--resume', type=str,   default=None,
                        help='Path to checkpoint directory to resume from '
                             '(e.g. checkpoints_ppo/50000000)')
    parser.add_argument('--seed',   type=int,   default=1)
    args = parser.parse_args()

    train(
        num_steps   = args.steps,
        num_envs    = args.envs,
        resume_path = args.resume,
        seed        = args.seed,
    )

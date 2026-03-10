"""
train_playground.py — SAC training using mujoco_playground's OP3 Joystick env.
Supports PPO-bootstrap: pre-fill the replay buffer with expert PPO transitions
and behaviorally-clone the actor before switching to SAC fine-tuning.

Env specs (from mujoco_playground):
  obs_dim   : 147  (49-element obs × 3-step history)
  action_dim: 20   (all joints; offset from default stand pose × 0.3 rad)
  ctrl_dt   : 0.02 s (50 Hz), 5 physics substeps

Usage
─────
    python train_playground.py                                       # fresh run
    python train_playground.py --resume checkpoints_playground/model_ep050000k.pt
    python train_playground.py --ppo_bootstrap checkpoints_ppo/000103219200
    python train_playground.py --envs 512                            # fewer envs
"""

from __future__ import annotations

import argparse
import functools
import os
import time
import warnings

warnings.filterwarnings(
    'ignore',
    message='overflow encountered in cast',
    category=RuntimeWarning,
)

import jax
import jax.numpy as jnp
import numpy as np
import torch

# ── JAX persistent XLA compilation cache ─────────────────────────────────────
_CACHE_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), '.jax_cache')
jax.config.update('jax_compilation_cache_dir', _CACHE_DIR)
jax.config.update('jax_persistent_cache_min_compile_time_secs', 5.0)
# ─────────────────────────────────────────────────────────────────────────────

from mujoco_playground._src.locomotion.op3.joystick import Joystick, default_config
from sac import SACAgent

# ─────────────────────────────── hyperparameters ────────────────────────────
N_ENVS           = 1024
MAX_TRANSITIONS  = 300_000_000
WARMUP_TRANS     = 10_000
UPDATE_FREQ      = 4
BATCH_SIZE       = 512
BUFFER_CAPACITY  = 1_000_000

LR               = 3e-4
GAMMA            = 0.99
TAU              = 0.005
HIDDEN           = 256

LOG_EVERY        = 50_000
SAVE_EVERY       = 500_000
SAVE_DIR         = 'checkpoints_playground'

# Bootstrap hyperparameters
BC_TRANSITIONS   = 200_000   # PPO transitions to collect before BC
BC_UPDATES       = 5_000     # supervised actor steps during BC warmup
# ─────────────────────────────────────────────────────────────────────────────

OBS_DIM    = 147
ACTION_DIM = 20


# ═══════════════════════════════════════════════════════════════════════════ #
#  Running observation normalizer (Welford online algorithm)                  #
# ═══════════════════════════════════════════════════════════════════════════ #

class RunningNormalizer:
    """
    Maintains online mean and variance (Welford) and clips at ±clip σ.
    Observations are stored normalized in the replay buffer so the buffer
    contents remain consistent across resumptions (normalizer state is
    saved alongside each checkpoint as a companion .npz file).
    """

    def __init__(self, shape: int, clip: float = 5.0):
        self.mean  = np.zeros(shape, dtype=np.float64)
        self.var   = np.ones(shape,  dtype=np.float64)
        self.count = np.float64(1e-8)
        self.clip  = clip

    def update(self, x: np.ndarray):
        """Update running stats with a new batch of raw observations."""
        x            = x.astype(np.float64)
        batch_mean   = x.mean(axis=0)
        batch_var    = x.var(axis=0)
        batch_count  = np.float64(x.shape[0])
        total        = self.count + batch_count
        delta        = batch_mean - self.mean
        self.mean    = self.mean + delta * batch_count / total
        m_a          = self.var * self.count
        m_b          = batch_var * batch_count
        self.var     = (m_a + m_b + delta**2 * self.count * batch_count / total) / total
        self.count   = total

    def normalize(self, x: np.ndarray) -> np.ndarray:
        std = np.sqrt(self.var + 1e-8)
        return np.clip((x.astype(np.float64) - self.mean) / std,
                       -self.clip, self.clip).astype(np.float32)

    def save(self, path: str):
        np.savez(path, mean=self.mean, var=self.var, count=self.count)

    def load(self, path: str):
        if os.path.exists(path):
            d = np.load(path)
            self.mean  = d['mean']
            self.var   = d['var']
            self.count = d['count']
            print(f'[Norm] Loaded ← {path}  (n={self.count:.0f})')


# ═══════════════════════════════════════════════════════════════════════════ #
#  Environment helpers                                                        #
# ═══════════════════════════════════════════════════════════════════════════ #

def _make_env() -> Joystick:
    cfg = default_config()
    cfg.nconmax = 16
    cfg.njmax   = 64
    return Joystick(config=cfg)


def _make_vmap_fns(env: Joystick):
    def _step_autoreset(state, action, rng):
        next_state  = env.step(state, action)
        reset_state = env.reset(rng)
        done        = next_state.done
        new_state   = jax.tree_util.tree_map(
            lambda r, n: jnp.where(done, r, n), reset_state, next_state,
        )
        return new_state.replace(reward=next_state.reward, done=next_state.done)

    v_reset          = jax.jit(jax.vmap(env.reset))
    v_step_autoreset = jax.jit(jax.vmap(_step_autoreset))
    return v_reset, v_step_autoreset


def _latest_checkpoint(save_dir: str) -> str | None:
    import glob
    candidates = glob.glob(os.path.join(save_dir, 'model_ep*k.pt'))
    return max(candidates, default=None)


# ═══════════════════════════════════════════════════════════════════════════ #
#  PPO bootstrap helper                                                       #
# ═══════════════════════════════════════════════════════════════════════════ #

def _load_ppo_fn(ckpt_path: str):
    """
    Load a Brax PPO checkpoint and return a vmapped, jit-compiled inference
    function:  (obs_batch, rng_batch) → (action_batch, extras).
    PPO bakes in its own obs-normalisation, so feed it RAW observations.
    """
    from brax.training.agents.ppo import networks as ppo_networks
    from brax.training.agents.ppo import train as ppo_train
    from mujoco_playground import registry, wrapper
    from mujoco_playground.config import locomotion_params

    ckpt_path  = os.path.abspath(ckpt_path)
    print(f'[Bootstrap] Loading PPO checkpoint: {ckpt_path}')

    ppo_params  = locomotion_params.brax_ppo_config('Op3Joystick', 'jax')
    env_cfg     = registry.get_default_config('Op3Joystick')
    env         = registry.load('Op3Joystick', config=env_cfg,
                                config_overrides={'nconmax': 16, 'njmax': 64})

    net_factory = functools.partial(
        ppo_networks.make_ppo_networks, **ppo_params.network_factory
    )
    train_params = {k: v for k, v in dict(ppo_params).items()
                    if k not in ('network_factory', 'num_envs', 'num_timesteps',
                                 'num_evals', 'num_resets_per_eval')}

    make_inference_fn, params, _ = ppo_train.train(
        environment=env,
        **train_params,
        num_envs=1, num_eval_envs=1, num_evals=0, num_resets_per_eval=0,
        num_timesteps=0,
        network_factory=net_factory, seed=1,
        restore_checkpoint_path=ckpt_path, save_checkpoint_path=None,
        wrap_env_fn=wrapper.wrap_for_brax_training,
    )

    raw_fn = make_inference_fn(params, deterministic=True)
    return jax.jit(jax.vmap(raw_fn))   # (obs_batch, rng_batch) → (act_batch, _)


# ═══════════════════════════════════════════════════════════════════════════ #
#  Training                                                                   #
# ═══════════════════════════════════════════════════════════════════════════ #

def train(
    resume_path:    str | None = None,
    n_envs:         int        = N_ENVS,
    ppo_bootstrap:  str | None = None,
):
    os.makedirs(SAVE_DIR, exist_ok=True)

    # ── SAC agent ────────────────────────────────────────────────────────────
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

    # ── Observation normalizer ────────────────────────────────────────────────
    normalizer = RunningNormalizer(OBS_DIM, clip=5.0)

    # ── Auto-resume ───────────────────────────────────────────────────────────
    if resume_path is None:
        resume_path = _latest_checkpoint(SAVE_DIR)
        if resume_path:
            print(f'Auto-resuming from latest checkpoint: {resume_path}')

    total_trans = 0
    if resume_path and os.path.exists(resume_path):
        total_trans = agent.load(resume_path)
        if total_trans == 0:
            import re
            m = re.search(r'model_ep(\d+)k\.pt$', os.path.basename(resume_path))
            if m:
                total_trans = int(m.group(1)) * 1000
                print(f'[SAC] Recovered total_trans={total_trans:,} from filename')
        # Load companion normalizer state if it exists
        normalizer.load(resume_path.replace('.pt', '_norm.npz'))

    # ── Environment ───────────────────────────────────────────────────────────
    print('Creating mujoco_playground Joystick environment …')
    env = _make_env()
    v_reset, v_step_autoreset = _make_vmap_fns(env)

    rng = jax.random.PRNGKey(42)
    rng, *init_rngs = jax.random.split(rng, n_envs + 1)

    print('Initialising environments and compiling JAX functions …')
    t0     = time.perf_counter()
    states = v_reset(jnp.stack(init_rngs))

    dummy_actions = jnp.zeros((n_envs, ACTION_DIM))
    rng, *step_rngs = jax.random.split(rng, n_envs + 1)
    _dummy = v_step_autoreset(states, dummy_actions, jnp.stack(step_rngs))
    jax.block_until_ready(_dummy.obs)

    print(f'JIT compile done in {time.perf_counter() - t0:.1f} s')

    rng, *init_rngs = jax.random.split(rng, n_envs + 1)
    states = v_reset(jnp.stack(init_rngs))
    obs_np = np.array(states.obs)   # raw, (n_envs, 147)

    # ── PPO bootstrap ─────────────────────────────────────────────────────────
    if ppo_bootstrap:
        print('─' * 72)
        v_ppo = _load_ppo_fn(ppo_bootstrap)

        # Phase 1 — collect PPO transitions to seed the replay buffer
        bc_steps = max(BC_TRANSITIONS // n_envs, 1)
        print(f'[Bootstrap] Collecting {bc_steps * n_envs:,} PPO transitions …')

        for step in range(bc_steps):
            rng, *act_rngs = jax.random.split(rng, n_envs + 1)
            ppo_acts_jax, _ = v_ppo(jnp.array(obs_np), jnp.stack(act_rngs))
            ppo_acts_np     = np.array(ppo_acts_jax)

            rng, *step_rngs = jax.random.split(rng, n_envs + 1)
            states = v_step_autoreset(states, ppo_acts_jax, jnp.stack(step_rngs))

            next_obs_np = np.array(states.obs)
            rewards_np  = np.array(states.reward)
            dones_np    = np.array(states.done, dtype=bool)

            # Update normalizer with raw obs, then store normalised transitions
            normalizer.update(obs_np)
            obs_norm      = normalizer.normalize(obs_np)
            next_obs_norm = normalizer.normalize(next_obs_np)
            agent.buffer.push_batch(obs_norm, ppo_acts_np, rewards_np,
                                    next_obs_norm, dones_np)
            obs_np = next_obs_np

        print(f'[Bootstrap] Buffer: {len(agent.buffer):,} transitions.')

        # Phase 2 — behavioural cloning: train actor to mimic PPO
        print(f'[Bootstrap] Behavioural cloning — {BC_UPDATES} updates …')
        for i in range(BC_UPDATES):
            obs_b, act_b, _, _, _ = agent.buffer.sample(BATCH_SIZE)
            bc_loss = agent.bc_update(obs_b.to(device), act_b.to(device))
            if (i + 1) % 1000 == 0:
                print(f'  BC {i+1:5d}/{BC_UPDATES}: loss = {bc_loss:.5f}')

        print('[Bootstrap] Complete — switching to SAC fine-tuning.')
        print('─' * 72)

        obs_np = np.array(states.obs)   # sync raw obs after bootstrap

    # ── Summary ───────────────────────────────────────────────────────────────
    print('─' * 72)
    print(f'Device        : {device}')
    print(f'Environments  : {n_envs}')
    print(f'Obs dim       : {OBS_DIM}')
    print(f'Action dim    : {ACTION_DIM}')
    print(f'Actor params  : {sum(p.numel() for p in agent.actor.parameters()):,}')
    print(f'Buffer cap    : {BUFFER_CAPACITY:,}')
    print(f'Starting from : {total_trans:,} transitions')
    print(f'Normalizer n  : {normalizer.count:.0f} samples seen')
    print('─' * 72)

    ep_returns     = np.zeros(n_envs, dtype=np.float32)
    finished_eps: list[float] = []
    last_log_at    = total_trans
    last_save_at   = total_trans
    trans_at_start = total_trans
    t_start        = time.perf_counter()

    while total_trans < MAX_TRANSITIONS:
        # ── Normalise obs, query actor ────────────────────────────────────────
        normalizer.update(obs_np)
        obs_norm = normalizer.normalize(obs_np)
        obs_t    = torch.FloatTensor(obs_norm).to(device)

        with torch.no_grad():
            actions_t, _ = agent.actor.sample(obs_t)

        actions_np  = actions_t.cpu().numpy()
        actions_jax = jnp.array(actions_np)

        # ── Step environments ─────────────────────────────────────────────────
        rng, *step_rngs = jax.random.split(rng, n_envs + 1)
        states = v_step_autoreset(states, actions_jax, jnp.stack(step_rngs))

        next_obs_np   = np.array(states.obs)
        rewards_np    = np.array(states.reward)
        dones_np      = np.array(states.done, dtype=bool)

        # ── Normalise next_obs and push to buffer (store normalised) ──────────
        next_obs_norm = normalizer.normalize(next_obs_np)
        agent.buffer.push_batch(obs_norm, actions_np, rewards_np,
                                next_obs_norm, dones_np)

        # ── Episode tracking ──────────────────────────────────────────────────
        ep_returns += rewards_np
        for i in np.where(dones_np)[0]:
            finished_eps.append(float(ep_returns[i]))
            ep_returns[i] = 0.0

        obs_np      = next_obs_np
        total_trans += n_envs

        # ── SAC updates ───────────────────────────────────────────────────────
        if total_trans >= WARMUP_TRANS:
            for _ in range(UPDATE_FREQ):
                agent.update()

        # ── Logging ───────────────────────────────────────────────────────────
        if total_trans - last_log_at >= LOG_EVERY:
            elapsed  = time.perf_counter() - t_start
            sps      = (total_trans - trans_at_start) / elapsed
            if finished_eps:
                mean_ret = np.mean(finished_eps)
                min_ret  = np.min(finished_eps)
                max_ret  = np.max(finished_eps)
            else:
                mean_ret = min_ret = max_ret = float('nan')

            print(
                f'Trans {total_trans:10,d} | '
                f'{sps/1000:6.1f}k sps | '
                f'Eps {len(finished_eps):6d} | '
                f'Ret {mean_ret:8.2f} [{min_ret:.1f}, {max_ret:.1f}] | '
                f'α {agent.alpha:.4f}'
            )
            finished_eps.clear()
            last_log_at = total_trans

        # ── Checkpointing ─────────────────────────────────────────────────────
        if total_trans - last_save_at >= SAVE_EVERY:
            path = os.path.join(SAVE_DIR, f'model_ep{total_trans // 1000:06d}k.pt')
            agent.save(path, total_trans=total_trans)
            normalizer.save(path.replace('.pt', '_norm.npz'))
            last_save_at = total_trans

    final_path = os.path.join(SAVE_DIR, 'model_final.pt')
    agent.save(final_path, total_trans=total_trans)
    normalizer.save(final_path.replace('.pt', '_norm.npz'))
    print(f'\nTraining complete — {total_trans:,} transitions in '
          f'{time.perf_counter() - t_start:.0f} s.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--resume', type=str, default=None,
                        help='SAC checkpoint to resume from')
    parser.add_argument('--envs',   type=int, default=N_ENVS,
                        help='Number of parallel MJX environments')
    parser.add_argument('--ppo_bootstrap', type=str, default=None,
                        metavar='PPO_CKPT_DIR',
                        help='Brax PPO checkpoint dir to bootstrap from '
                             '(e.g. checkpoints_ppo/000103219200). '
                             'Fills the replay buffer with expert transitions '
                             'then behaviorally clones the actor before SAC.')
    args = parser.parse_args()
    train(
        resume_path   = args.resume,
        n_envs        = args.envs,
        ppo_bootstrap = args.ppo_bootstrap,
    )

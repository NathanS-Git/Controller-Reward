"""
train.py — Training loop for the Branching DQN bipedal controller.

Usage:
    python train.py                   # start from scratch
    python train.py --resume checkpoints/model_ep005000.pt

The agent learns to move the OP3 robot in whatever direction the internal
"joystick" command specifies.  The command direction and magnitude change
gradually each step (simulating a human slowly moving a joystick) with
occasional jumps to new random directions.
"""

import argparse
import os

import numpy as np

from dqn   import DQNAgent
from robot import RobotEnv

# ─────────────────────────────── hyperparameters ────────────────────────────
XML_FILE     = 'robotis_op3/scene.xml'
SAVE_DIR     = 'checkpoints'

MAX_EPISODES  = 50_000
WARMUP_STEPS  = 10_000      # fill buffer before starting gradient updates
UPDATE_FREQ   = 2           # gradient steps per control step (after warmup)

EPS_START        = 1.0
EPS_END          = 0.05
EPS_DECAY_STEPS  = 150_000  # linear decay over this many *control* steps

FALL_PENALTY  = -20.0       # extra reward when robot falls (body below MIN_HEIGHT)

LOG_EVERY   = 100           # episodes between console logs
SAVE_EVERY  = 500           # episodes between checkpoint saves
# ─────────────────────────────────────────────────────────────────────────────


def linear_epsilon(step: int) -> float:
    return max(EPS_END, EPS_START - (EPS_START - EPS_END) * step / EPS_DECAY_STEPS)


def train(resume_path: str | None = None):
    os.makedirs(SAVE_DIR, exist_ok=True)

    env = RobotEnv(XML_FILE, training=True)

    agent = DQNAgent(
        obs_dim         = env.obs_dim,
        n_joints        = env.n_joints,
        n_actions       = RobotEnv.N_DISCRETE_ACTIONS,
        lr              = 3e-4,
        gamma           = 0.99,
        tau             = 0.005,
        batch_size      = 256,
        buffer_capacity = 150_000,
    )

    start_episode = 1
    if resume_path and os.path.exists(resume_path):
        agent.load(resume_path)
        # Infer episode number from filename if it contains one
        base = os.path.basename(resume_path)
        if 'ep' in base:
            try:
                start_episode = int(''.join(filter(str.isdigit, base.split('ep')[1]))) + 1
            except (IndexError, ValueError):
                pass

    print('─' * 60)
    print(f'Device          : {agent.device}')
    print(f'Obs dim         : {env.obs_dim}')
    print(f'Joints          : {env.n_joints}')
    print(f'Actions / joint : {RobotEnv.N_DISCRETE_ACTIONS}')
    print(f'Network params  : {sum(p.numel() for p in agent.online.parameters()):,}')
    print(f'Warmup steps    : {WARMUP_STEPS:,}')
    print('─' * 60)

    total_steps    = 0
    reward_history = []

    for episode in range(start_episode, MAX_EPISODES + 1):
        obs    = env.reset()
        ep_ret = 0.0
        done   = False

        while not done:
            eps    = linear_epsilon(total_steps)
            action = agent.act(obs, eps)

            next_obs, reward, done, info = env.step(action)

            # Extra penalty when robot actually falls (not just timeout)
            if done and info['base_height'] < RobotEnv.MIN_HEIGHT:
                reward += FALL_PENALTY

            agent.buffer.push(obs, action, reward, next_obs, done)

            obs       = next_obs
            ep_ret   += reward
            total_steps += 1

            # Start training once the buffer is warm
            if total_steps >= WARMUP_STEPS:
                for _ in range(UPDATE_FREQ):
                    agent.update()

        reward_history.append(ep_ret)

        # ── logging ──────────────────────────────────────────────────────────
        if episode % LOG_EVERY == 0:
            recent = reward_history[-LOG_EVERY:]
            print(
                f'Ep {episode:6d} | '
                f'Steps {total_steps:9,d} | '
                f'Avg {np.mean(recent):8.1f} | '
                f'Min {np.min(recent):8.1f} | '
                f'Max {np.max(recent):8.1f} | '
                f'ε {linear_epsilon(total_steps):.3f}'
            )

        # ── checkpointing ────────────────────────────────────────────────────
        if episode % SAVE_EVERY == 0:
            path = os.path.join(SAVE_DIR, f'model_ep{episode:06d}.pt')
            agent.save(path)

    agent.save(os.path.join(SAVE_DIR, 'model_final.pt'))
    env.close()
    print('Training complete.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--resume', type=str, default=None,
                        help='Path to checkpoint to resume from')
    args = parser.parse_args()
    train(resume_path=args.resume)

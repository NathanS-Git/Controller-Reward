"""
play.py — Test a trained SAC model with a physical gamepad.

Usage:
    python play.py                                      # checkpoints/model_final.pt
    python play.py checkpoints/model_ep0500k.pt

Controls:
    Left stick   → move robot (speed ∝ deflection magnitude)
    Start        → reset episode
    Back/Select  → quit

Axis mapping (SDL/pygame default):
    Axis 0  left stick horizontal   (left = −1, right = +1)
    Axis 1  left stick vertical     (up   = −1, down  = +1)  — we invert Y

Adjust AXIS_X / AXIS_Y if your controller uses different indices.
"""

import os
import sys

import numpy as np
import pygame

from robot import RobotEnv
from sac   import SACAgent

# ─────────────────────────────── settings ───────────────────────────────────
XML_FILE  = 'robotis_op3/scene_train.xml'
DEADZONE  = 0.10     # ignore deflection below this magnitude
AXIS_X    = 0        # left stick horizontal
AXIS_Y    = 1        # left stick vertical
BTN_RESET = 7        # Start (Xbox) / Options (PS)
BTN_QUIT  = (6,)     # Back (Xbox) / Select / Share
# ─────────────────────────────────────────────────────────────────────────────


def _deadzone(v: float) -> float:
    """Remove deadzone and rescale so the full range is still ±1."""
    if abs(v) < DEADZONE:
        return 0.0
    sign = 1.0 if v > 0.0 else -1.0
    return sign * (abs(v) - DEADZONE) / (1.0 - DEADZONE)


def read_joystick(js: pygame.joystick.JoystickType) -> tuple[np.ndarray, float]:
    """
    Read the left stick.
    Returns (direction, magnitude) where direction is a float32 unit vector
    and magnitude ∈ [0, 1].
    """
    x =  _deadzone(js.get_axis(AXIS_X))
    y = -_deadzone(js.get_axis(AXIS_Y))   # invert: push up → +Y

    magnitude = float(np.clip(np.hypot(x, y), 0.0, 1.0))
    if magnitude < 1e-6:
        return np.array([1.0, 0.0], dtype=np.float32), 0.0

    direction = np.array([x, y], dtype=np.float32) / magnitude
    return direction, magnitude


def play(model_path: str):
    # ── Controller ───────────────────────────────────────────────────────────
    pygame.init()
    pygame.joystick.init()

    if pygame.joystick.get_count() == 0:
        print('No controller detected. Plug one in and retry.')
        sys.exit(1)

    js = pygame.joystick.Joystick(0)
    js.init()
    print(f'Controller : {js.get_name()}')
    print(f'Axes {js.get_numaxes()}  Buttons {js.get_numbuttons()}')
    print()
    print('Controls:')
    print('  Left stick       — steer (speed ∝ deflection)')
    print('  Start / Options  — reset episode')
    print('  Back / Select    — quit')
    print()

    # ── Environment (CPU MuJoCo for rendering) ───────────────────────────────
    env = RobotEnv(XML_FILE, training=False)

    # ── SAC agent (greedy inference) ─────────────────────────────────────────
    # action_dim matches training: policy controls leg joints only (12-dim)
    agent = SACAgent(obs_dim=env.obs_dim, action_dim=env.N_LEG_JOINTS)

    if os.path.exists(model_path):
        agent.load(model_path)
    else:
        print(f'[Warning] No checkpoint at "{model_path}" — using random policy.')

    # ── Main loop ────────────────────────────────────────────────────────────
    obs     = env.reset()
    clock   = pygame.time.Clock()
    running = True

    while running:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            elif event.type == pygame.JOYBUTTONDOWN:
                if event.button == BTN_RESET:
                    obs = env.reset()
                    print('Episode reset.')
                elif event.button in BTN_QUIT:
                    running = False

        pygame.event.pump()

        direction, magnitude = read_joystick(js)
        env.set_command(direction, magnitude)

        # Deterministic (greedy) action: no exploration noise
        action = agent.act(obs, deterministic=True)
        obs, reward, done, info = env.step(action)

        env.render()

        if done:
            h      = info['base_height']
            reason = 'fell' if h < RobotEnv.MIN_HEIGHT else 'timeout'
            print(f'Episode ended ({reason}, height = {h:.3f} m). Resetting…')
            obs = env.reset()

        clock.tick(60)

    env.close()
    pygame.quit()
    print('Goodbye.')


def _latest_checkpoint(save_dir: str = 'checkpoints') -> str:
    """Return the most recent checkpoint path, falling back to model_final.pt."""
    import glob
    candidates = glob.glob(os.path.join(save_dir, 'model_ep*k.pt'))
    if candidates:
        return max(candidates)
    return os.path.join(save_dir, 'model_final.pt')


if __name__ == '__main__':
    path = sys.argv[1] if len(sys.argv) > 1 else _latest_checkpoint()
    play(path)

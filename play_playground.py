"""
play_playground.py — Test a mujoco_playground-trained SAC policy with a gamepad.

Obs mirrors Joystick._get_obs exactly:
  49 elements = gyro(3) + gravity(3) + command(3) + (joint_pos − default)(20) + last_action(20)
  147 elements = 3-step history stacked (newest first)

Action mirrors Joystick.step:
  motor_targets = default_pose + action * 0.3 rad

Usage:
    python play_playground.py                                        # auto-detect latest
    python play_playground.py checkpoints_playground/model_ep050000k.pt

Controls:
    Left stick X/Y   → forward/backward + strafe
    Right stick X    → yaw (rotate in place)
    Start / Options  → reset episode
    Back / Select    → quit
"""

from __future__ import annotations

import glob
import os
import sys

import mujoco
from mujoco import viewer
import numpy as np
import pygame
import torch

from sac import SACAgent
from mujoco_playground._src.locomotion.op3 import op3_constants as consts
from mujoco_playground._src.locomotion.op3.base import get_assets


# ─────────────────── observation normalizer (mirrors train_playground.py) ────
class RunningNormalizer:
    def __init__(self, shape: int, clip: float = 5.0):
        self.mean  = np.zeros(shape, dtype=np.float64)
        self.var   = np.ones(shape,  dtype=np.float64)
        self.count = np.float64(1e-8)
        self.clip  = clip

    def normalize(self, x: np.ndarray) -> np.ndarray:
        std = np.sqrt(self.var + 1e-8)
        return np.clip((x.astype(np.float64) - self.mean) / std,
                       -self.clip, self.clip).astype(np.float32)

    def load(self, path: str) -> bool:
        if not os.path.exists(path):
            return False
        d = np.load(path)
        self.mean  = d['mean']
        self.var   = d['var']
        self.count = d['count']
        print(f'Normalizer : loaded ← {path}  (n={self.count:.0f})')
        return True
# ─────────────────────────────────────────────────────────────────────────────

# ─────────────────────────────── constants ──────────────────────────────────
SAVE_DIR      = 'checkpoints_playground'
CTRL_DT       = 0.02          # 50 Hz — must match training
SIM_DT        = 0.004
N_SUBSTEPS    = int(CTRL_DT / SIM_DT)   # 5
ACTION_SCALE  = 0.3
OBS_HISTORY   = 3
OBS_PER_STEP  = 49
OBS_DIM       = OBS_HISTORY * OBS_PER_STEP    # 147
ACTION_DIM    = 20
KP            = 21.1
KD            = 1.084
MIN_HEIGHT    = 0.21
MIN_GRAVITY_Z = 0.85

# Command velocity limits (must match playground training ranges)
MAX_LIN_X   =  1.5
MIN_LIN_X   = -0.6
MAX_LIN_Y   =  0.8
MAX_ANG_YAW =  0.7

# Controller layout
DEADZONE  = 0.10
AXIS_LX   = 0     # left stick horizontal  → strafe (vy)
AXIS_LY   = 1     # left stick vertical    → forward/backward (vx), inverted
AXIS_RX   = 2     # right stick horizontal → yaw
BTN_RESET = 7     # Start (Xbox) / Options (PS)
BTN_QUIT  = (6,)  # Back (Xbox) / Share (PS)
# ─────────────────────────────────────────────────────────────────────────────


def _load_mj_model() -> mujoco.MjModel:
    """Load the playground OP3 model for CPU simulation."""
    xml_text = consts.FEET_ONLY_XML.read_text()
    assets   = get_assets()
    model    = mujoco.MjModel.from_xml_string(xml_text, assets)
    model.opt.timestep = SIM_DT
    # Match playground's PD gains
    model.dof_damping[6:]       = KD
    model.actuator_gainprm[:, 0] = KP
    model.actuator_biasprm[:, 1] = -KP
    return model


def _sensor_data(model: mujoco.MjModel, data: mujoco.MjData, name: str) -> np.ndarray:
    sid = model.sensor(name).id
    adr = model.sensor_adr[sid]
    dim = model.sensor_dim[sid]
    return data.sensordata[adr : adr + dim].copy()


def _deadzone(v: float) -> float:
    if abs(v) < DEADZONE:
        return 0.0
    sign = 1.0 if v > 0 else -1.0
    return sign * (abs(v) - DEADZONE) / (1.0 - DEADZONE)


def _latest_checkpoint() -> str:
    candidates = glob.glob(os.path.join(SAVE_DIR, 'model_ep*k.pt'))
    return max(candidates, default=os.path.join(SAVE_DIR, 'model_final.pt'))


# ─────────────────────────────────────────────────────────────────────────────

def play(model_path: str) -> None:
    # ── Controller ───────────────────────────────────────────────────────────
    pygame.init()
    pygame.joystick.init()

    if pygame.joystick.get_count() == 0:
        print('No controller detected. Plug one in and retry.')
        sys.exit(1)

    js = pygame.joystick.Joystick(0)
    js.init()
    has_rx = js.get_numaxes() > AXIS_RX
    print(f'Controller : {js.get_name()}')
    print(f'Axes {js.get_numaxes()}  Buttons {js.get_numbuttons()}')
    if not has_rx:
        print('[Info] Right stick not detected — yaw disabled.')
    print()
    print('Controls:')
    print('  Left stick           → move (forward/back/strafe)')
    print('  Right stick X        → yaw')
    print('  Start / Options      → reset episode')
    print('  Back / Select        → quit')
    print()

    # ── MuJoCo model ─────────────────────────────────────────────────────────
    mj_model = _load_mj_model()
    mj_data  = mujoco.MjData(mj_model)

    default_pose = mj_model.keyframe('stand_bent_knees').qpos[7:].copy()
    lowers       = mj_model.actuator_ctrlrange[:, 0]
    uppers       = mj_model.actuator_ctrlrange[:, 1]
    torso_id     = mj_model.body(consts.ROOT_BODY).id

    # ── SAC agent ─────────────────────────────────────────────────────────────
    agent = SACAgent(obs_dim=OBS_DIM, action_dim=ACTION_DIM)
    if os.path.exists(model_path):
        agent.load(model_path)
        print(f'Model      : loaded ← {model_path}')
    else:
        print(f'[Warning] No checkpoint at "{model_path}" — using random policy.')

    # ── Observation normalizer ─────────────────────────────────────────────────
    normalizer = RunningNormalizer(OBS_DIM)
    norm_path  = model_path.replace('.pt', '_norm.npz')
    if not normalizer.load(norm_path):
        print('[Warning] No normalizer file found — observations will NOT be normalized.')
        print(f'          (expected: {norm_path})')

    # ── Episode state ─────────────────────────────────────────────────────────
    obs_history  = np.zeros(OBS_DIM, dtype=np.float32)
    last_action  = np.zeros(ACTION_DIM, dtype=np.float32)
    command      = np.zeros(3, dtype=np.float32)   # [vx, vy, yaw]
    ep_reward    = 0.0

    def reset_episode():
        nonlocal obs_history, last_action, ep_reward
        kid = mj_model.keyframe('stand_bent_knees').id
        mujoco.mj_resetDataKeyframe(mj_model, mj_data, kid)
        mujoco.mj_forward(mj_model, mj_data)
        obs_history[:] = 0.0
        last_action[:] = 0.0
        ep_reward       = 0.0

    reset_episode()

    # ── Viewer (passive — lets MuJoCo render while we drive the loop) ─────────
    render_viewer = viewer.launch_passive(mj_model, mj_data)
    clock = pygame.time.Clock()

    print('Running. Press Start to reset, Back/Select to quit.')
    running = True

    while running and render_viewer.is_running():
        # ── Gamepad events ────────────────────────────────────────────────────
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            elif event.type == pygame.JOYBUTTONDOWN:
                if event.button == BTN_RESET:
                    print(f'Reset. Episode reward = {ep_reward:.2f}')
                    reset_episode()
                elif event.button in BTN_QUIT:
                    running = False

        pygame.event.pump()

        # ── Command from sticks ───────────────────────────────────────────────
        raw_ly = _deadzone(js.get_axis(AXIS_LY))
        raw_lx = _deadzone(js.get_axis(AXIS_LX))

        # Left stick: Y → vx (forward = negative axis → positive vx)
        vx = float(np.clip(-raw_ly * MAX_LIN_X, MIN_LIN_X, MAX_LIN_X))
        vy = float(np.clip(-raw_lx * MAX_LIN_Y, -MAX_LIN_Y, MAX_LIN_Y))
        yaw = 0.0
        if has_rx:
            raw_rx = _deadzone(js.get_axis(AXIS_RX))
            yaw = float(np.clip(-raw_rx * MAX_ANG_YAW, -MAX_ANG_YAW, MAX_ANG_YAW))

        command[:] = [vx, vy, yaw]

        # ── Build observation (mirrors Joystick._get_obs) ─────────────────────
        gyro    = _sensor_data(mj_model, mj_data, consts.GYRO_SENSOR)     # (3,)
        gravity = _sensor_data(mj_model, mj_data, consts.GRAVITY_SENSOR)  # (3,)
        joints  = mj_data.qpos[7:] - default_pose                         # (20,)

        obs49 = np.concatenate([gyro, gravity, command, joints, last_action]).astype(np.float32)
        obs_history = np.roll(obs_history, OBS_PER_STEP)
        obs_history[:OBS_PER_STEP] = obs49

        # ── Policy ────────────────────────────────────────────────────────────
        obs_norm = normalizer.normalize(obs_history)
        obs_t = torch.FloatTensor(obs_norm).unsqueeze(0).to(agent.device)
        with torch.no_grad():
            action_t, _ = agent.actor.sample(obs_t)
        action_np   = action_t.cpu().numpy()[0]      # (20,)

        # ── Apply action ──────────────────────────────────────────────────────
        targets = np.clip(default_pose + action_np * ACTION_SCALE, lowers, uppers)
        mj_data.ctrl[:] = targets
        last_action[:] = action_np

        for _ in range(N_SUBSTEPS):
            mujoco.mj_step(mj_model, mj_data)

        # ── Reward proxy for logging ──────────────────────────────────────────
        ep_reward += float(gravity[2])   # crude proxy: how upright is the robot

        # ── Termination check ─────────────────────────────────────────────────
        torso_z   = float(mj_data.xpos[torso_id, 2])
        gravity_z = float(gravity[2])
        done = (torso_z < MIN_HEIGHT) or (gravity_z < MIN_GRAVITY_Z)
        if done:
            reason = 'fell (height)' if torso_z < MIN_HEIGHT else 'tipped over'
            print(f'Episode ended ({reason}, z={torso_z:.3f} m, grav_z={gravity_z:.2f}). Resetting…')
            reset_episode()

        # ── Render ────────────────────────────────────────────────────────────
        render_viewer.sync()
        clock.tick(50)   # 50 Hz to match ctrl_dt

    render_viewer.close()
    pygame.quit()
    print('Goodbye.')


if __name__ == '__main__':
    path = sys.argv[1] if len(sys.argv) > 1 else _latest_checkpoint()
    play(path)

"""
play_ppo.py — Test a Brax PPO-trained Op3Joystick policy with a gamepad.

Loads a Brax PPO checkpoint and runs inference with CPU MuJoCo for rendering.
The obs construction mirrors Joystick._get_obs exactly (same as play_playground.py).

Usage:
    python play_ppo.py                                  # auto-detect latest checkpoint
    python play_ppo.py checkpoints_ppo/100000000        # specific step checkpoint

Controls:
    Left stick X/Y   → strafe / forward-backward
    Right stick X    → yaw
    Start / Options  → reset episode
    Back / Select    → quit
"""

from __future__ import annotations

import functools
import glob
import os
import sys

import jax
import jax.numpy as jnp
import mujoco
from mujoco import viewer
import numpy as np
import pygame

from brax.training.agents.ppo import networks as ppo_networks
from brax.training.agents.ppo import train as ppo
from mujoco_playground import registry, wrapper
from mujoco_playground.config import locomotion_params
from mujoco_playground._src.locomotion.op3 import op3_constants as consts
from mujoco_playground._src.locomotion.op3.base import get_assets

import warnings
warnings.filterwarnings('ignore', category=RuntimeWarning, module='jax')

# ─────────────────────────────── constants ──────────────────────────────────
ENV_NAME      = 'Op3Joystick'
SAVE_DIR      = 'checkpoints_ppo'
CTRL_DT       = 0.02
SIM_DT        = 0.004
N_SUBSTEPS    = int(CTRL_DT / SIM_DT)
ACTION_SCALE  = 0.3
OBS_HISTORY   = 3
OBS_PER_STEP  = 49
OBS_DIM       = OBS_HISTORY * OBS_PER_STEP   # 147
KP            = 21.1
KD            = 1.084
MIN_HEIGHT    = 0.21
MIN_GRAVITY_Z = 0.85
NCONMAX       = 16
NJMAX         = 64
MAX_LIN_X     =  1.5
MIN_LIN_X     = -0.6
MAX_LIN_Y     =  0.8
MAX_ANG_YAW   =  0.7
DEADZONE      = 0.10
AXIS_LX       = 0
AXIS_LY       = 1
AXIS_RX       = 2
BTN_RESET     = 7
BTN_QUIT      = (6,)
# ─────────────────────────────────────────────────────────────────────────────


def _latest_checkpoint() -> str | None:
    if not os.path.isdir(SAVE_DIR):
        return None
    subdirs = [
        d for d in os.listdir(SAVE_DIR)
        if os.path.isdir(os.path.join(SAVE_DIR, d)) and d.isdigit()
    ]
    if not subdirs:
        return None
    return os.path.join(SAVE_DIR, max(subdirs, key=int))


def _load_inference_fn(ckpt_path: str):
    """Load Brax PPO checkpoint → returns a jit'd inference function."""
    ckpt_path = os.path.abspath(ckpt_path)
    print(f'Loading PPO checkpoint: {ckpt_path}')

    ppo_params = locomotion_params.brax_ppo_config(ENV_NAME, 'jax')
    env_cfg    = registry.get_default_config(ENV_NAME)
    cfg_ov     = {'nconmax': NCONMAX, 'njmax': NJMAX}

    env = registry.load(ENV_NAME, config=env_cfg, config_overrides=cfg_ov)

    network_factory = functools.partial(
        ppo_networks.make_ppo_networks,
        **ppo_params.network_factory,
    )
    # Exclude keys we override explicitly to avoid duplicate-keyword TypeError
    training_params = {
        k: v for k, v in dict(ppo_params).items()
        if k not in ('network_factory', 'num_envs', 'num_timesteps',
                     'num_evals', 'num_resets_per_eval')
    }

    # Run ppo.train with 0 timesteps just to load params and get inference fn
    make_inference_fn, params, _ = ppo.train(
        environment=env,
        **training_params,
        num_envs=1,
        num_eval_envs=1,
        num_evals=0,
        num_resets_per_eval=0,
        num_timesteps=0,
        network_factory=network_factory,
        seed=1,
        restore_checkpoint_path=ckpt_path,
        save_checkpoint_path=None,
        wrap_env_fn=wrapper.wrap_for_brax_training,
    )

    inference_fn = make_inference_fn(params, deterministic=True)
    return jax.jit(inference_fn)


def _load_mj_model() -> mujoco.MjModel:
    xml_text = consts.FEET_ONLY_XML.read_text()
    assets   = get_assets()
    model    = mujoco.MjModel.from_xml_string(xml_text, assets)
    model.opt.timestep = SIM_DT
    model.dof_damping[6:]        = KD
    model.actuator_gainprm[:, 0] = KP
    model.actuator_biasprm[:, 1] = -KP
    return model


def _sensor_data(model, data, name):
    sid = model.sensor(name).id
    adr = model.sensor_adr[sid]
    dim = model.sensor_dim[sid]
    return data.sensordata[adr : adr + dim].copy()


def _deadzone(v: float) -> float:
    if abs(v) < DEADZONE:
        return 0.0
    sign = 1.0 if v > 0 else -1.0
    return sign * (abs(v) - DEADZONE) / (1.0 - DEADZONE)


def play(ckpt_path: str) -> None:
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
    if not has_rx:
        print('[Info] Right stick not detected — yaw disabled.')
    print()
    print('Controls:')
    print('  Left stick      → move (forward/back/strafe)')
    print('  Right stick X   → yaw')
    print('  Start / Options → reset episode')
    print('  Back / Select   → quit')
    print()

    # ── PPO policy ───────────────────────────────────────────────────────────
    inference_fn = _load_inference_fn(ckpt_path)
    rng = jax.random.PRNGKey(0)

    # ── CPU MuJoCo for rendering ──────────────────────────────────────────────
    mj_model     = _load_mj_model()
    mj_data      = mujoco.MjData(mj_model)
    default_pose = mj_model.keyframe('stand_bent_knees').qpos[7:].copy()
    lowers       = mj_model.actuator_ctrlrange[:, 0]
    uppers       = mj_model.actuator_ctrlrange[:, 1]
    torso_id     = mj_model.body(consts.ROOT_BODY).id

    # ── Episode state ─────────────────────────────────────────────────────────
    obs_history = np.zeros(OBS_DIM, dtype=np.float32)
    last_action = np.zeros(mj_model.nu, dtype=np.float32)
    command     = np.zeros(3, dtype=np.float32)

    def reset_episode():
        nonlocal obs_history, last_action
        kid = mj_model.keyframe('stand_bent_knees').id
        mujoco.mj_resetDataKeyframe(mj_model, mj_data, kid)
        mujoco.mj_forward(mj_model, mj_data)
        obs_history[:] = 0.0
        last_action[:] = 0.0

    reset_episode()

    render_viewer = viewer.launch_passive(mj_model, mj_data)
    clock = pygame.time.Clock()
    print('Running. Press Start to reset, Back/Select to quit.')

    running = True
    while running and render_viewer.is_running():
        # ── Events ────────────────────────────────────────────────────────────
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            elif event.type == pygame.JOYBUTTONDOWN:
                if event.button == BTN_RESET:
                    reset_episode()
                    print('Episode reset.')
                elif event.button in BTN_QUIT:
                    running = False
        pygame.event.pump()

        # ── Command from sticks ───────────────────────────────────────────────
        vx  = float(np.clip(-_deadzone(js.get_axis(AXIS_LY)) * MAX_LIN_X,
                            MIN_LIN_X, MAX_LIN_X))
        vy  = float(np.clip(-_deadzone(js.get_axis(AXIS_LX)) * MAX_LIN_Y,
                            -MAX_LIN_Y, MAX_LIN_Y))
        yaw = 0.0
        if has_rx:
            yaw = float(np.clip(-_deadzone(js.get_axis(AXIS_RX)) * MAX_ANG_YAW,
                                -MAX_ANG_YAW, MAX_ANG_YAW))
        command[:] = [vx, vy, yaw]

        # ── Observation (mirrors Joystick._get_obs) ───────────────────────────
        gyro    = _sensor_data(mj_model, mj_data, consts.GYRO_SENSOR)
        gravity = _sensor_data(mj_model, mj_data, consts.GRAVITY_SENSOR)
        joints  = mj_data.qpos[7:] - default_pose

        obs49 = np.concatenate([gyro, gravity, command, joints, last_action]).astype(np.float32)
        obs_history = np.roll(obs_history, OBS_PER_STEP)
        obs_history[:OBS_PER_STEP] = obs49

        # ── PPO inference ─────────────────────────────────────────────────────
        rng, act_rng = jax.random.split(rng)
        obs_jax   = jnp.array(obs_history)
        action, _ = inference_fn(obs_jax, act_rng)
        action_np = np.array(action)    # (20,)

        # ── Apply action ──────────────────────────────────────────────────────
        targets = np.clip(default_pose + action_np * ACTION_SCALE, lowers, uppers)
        mj_data.ctrl[:] = targets
        last_action[:]  = action_np

        for _ in range(N_SUBSTEPS):
            mujoco.mj_step(mj_model, mj_data)

        # ── Termination check ─────────────────────────────────────────────────
        torso_z   = float(mj_data.xpos[torso_id, 2])
        gravity_z = float(gravity[2])
        done      = (torso_z < MIN_HEIGHT) or (gravity_z < MIN_GRAVITY_Z)
        if done:
            reason = 'fell (height)' if torso_z < MIN_HEIGHT else 'tipped over'
            print(f'Episode ended ({reason}, z={torso_z:.3f} m). Resetting…')
            reset_episode()

        render_viewer.sync()
        clock.tick(50)

    render_viewer.close()
    pygame.quit()
    print('Goodbye.')


if __name__ == '__main__':
    ckpt = sys.argv[1] if len(sys.argv) > 1 else _latest_checkpoint()
    if ckpt is None:
        print(f'No checkpoint found in {SAVE_DIR}/. Train first with: python train_ppo.py')
        sys.exit(1)
    play(ckpt)

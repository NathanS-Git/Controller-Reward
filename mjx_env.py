"""
mjx_env.py — GPU-vectorised MuJoCo environment via MuJoCo MJX (JAX backend).

Running N_ENVS parallel simulations entirely on the GPU lets training collect
orders-of-magnitude more experience per second compared to single-env CPU MuJoCo.

Design
──────
• Pure-functional API: reset(rng) → (State, obs),  step(state, action, rng) → …
• NamedTuple State → JAX pytree, so vmap / jit work transparently.
• step_and_autoreset wraps step with an inline reset for done episodes —
  the canonical JAX-RL pattern for static-shape vectorised environments.
• Foot contact is detected via body Z-position (xpos), since cfrc_ext is
  not available in MJX.  The threshold is calibrated from the OP3 model geometry.
• Direction command uses an OU-like smooth update (same as robot.py).
"""

from __future__ import annotations

import os
from typing import NamedTuple

import jax
import jax.numpy as jnp
import mujoco
import numpy as np
from mujoco import mjx

# ── Model (loaded once at import, GPU transfer happens here) ─────────────────
_XML = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                    'robotis_op3', 'scene_train.xml')

_mj_model: mujoco.MjModel = mujoco.MjModel.from_xml_path(_XML)
_mjx_model: mjx.Model     = mjx.put_model(_mj_model)

# Template data: the default-pose reset state transferred to JAX/GPU.
# Used as the starting point for every episode reset (we then add perturbations).
_mj_data = mujoco.MjData(_mj_model)
mujoco.mj_resetData(_mj_model, _mj_data)
_template: mjx.Data = mjx.put_data(_mj_model, _mj_data)

# Body indices needed for reward computation
_L_FOOT = int(mujoco.mj_name2id(_mj_model, mujoco.mjtObj.mjOBJ_BODY, 'l_ank_roll_link'))
_R_FOOT = int(mujoco.mj_name2id(_mj_model, mujoco.mjtObj.mjOBJ_BODY, 'r_ank_roll_link'))

# The l/r_ank_roll_link body centre sits ~0.0305 m above the ground when
# the foot is flat.  Anything below 0.045 m counts as "in contact".
_FOOT_Z_THRESH = jnp.float32(0.045)

# ── Simulation constants (must match robot.py) ───────────────────────────────
N_JOINTS       = 20
N_LEG_JOINTS   = 12   # joints controlled by the policy (indices 8–19, legs only)
N_UPPER_JOINTS = 8    # head + arms, locked at default pose
TARGET_HEIGHT  = jnp.float32(0.27)
MIN_HEIGHT     = jnp.float32(0.12)
ACTION_REPEAT  = 4
MAX_STEPS      = 1000  # shorter episodes → faster credit assignment

# Action scale: policy output in [-1, 1] is multiplied by this before being
# added to the current joint position (delta-position control).
# 0.3 rad/step ≈ 1.5 rad/s at 5 Hz effective control — realistic for OP3.
ACTION_SCALE   = jnp.float32(0.3)

# Reward weights (mujoco_playground-inspired)
W_TRACKING     = jnp.float32(1.5)   # exponential velocity-tracking reward
W_LIN_VEL_Z   = jnp.float32(2.0)   # penalise vertical CoM bounce
W_ANG_VEL_XY  = jnp.float32(0.05)  # penalise pitch/roll rate
W_ORIENTATION  = jnp.float32(5.0)   # penalise tilt (was 0.8 — far too weak)
W_HEIGHT       = jnp.float32(0.5)   # Gaussian peak at TARGET_HEIGHT
W_TORQUES      = jnp.float32(0.0002)# leg joint magnitude (energy)
W_ACTION_RATE  = jnp.float32(0.01)  # leg joint delta (smooth actions)
W_GAIT         = jnp.float32(0.4)   # alternating bipedal foot contact

# Direction-command dynamics
DIR_CHANGE_SPEED = jnp.float32(0.025)
MAG_CHANGE_SPEED = jnp.float32(0.015)
DIR_NOISE        = jnp.float32(0.008)
MAG_NOISE        = jnp.float32(0.005)
NEW_TARGET_PROB  = jnp.float32(0.005)
STILL_PROB       = jnp.float32(0.003)
RESUME_PROB      = jnp.float32(0.010)


# ── Per-environment state ────────────────────────────────────────────────────

class EnvState(NamedTuple):
    """All per-environment state as a JAX pytree (NamedTuple of arrays)."""
    mjx_data:      mjx.Data        # full MuJoCo simulation state on GPU
    joint_targets: jnp.ndarray    # (N_JOINTS,) — current position targets
    prev_targets:  jnp.ndarray    # (N_JOINTS,) — targets from previous step (jerk)
    cmd_dir:       jnp.ndarray    # (2,)  — commanded direction unit vector
    cmd_mag:       jnp.ndarray    # ()    — commanded magnitude in [0, 1]
    cur_angle:     jnp.ndarray    # ()    — current angle for smooth dynamics
    tgt_angle:     jnp.ndarray    # ()    — target angle
    tgt_mag:       jnp.ndarray    # ()    — target magnitude
    step_count:    jnp.ndarray    # ()    — int32 steps since last reset


# ── Observation ──────────────────────────────────────────────────────────────

def _get_obs(state: EnvState) -> jnp.ndarray:
    """54-dimensional observation vector (matches robot.py exactly)."""
    d = state.mjx_data
    return jnp.concatenate([
        d.qpos[7:27],                                    # 20  joint positions
        d.qvel[6:26],                                    # 20  joint velocities
        d.qpos[2:3],                                     #  1  base height
        d.qpos[3:7],                                     #  4  quaternion (w,x,y,z)
        d.qvel[0:3],                                     #  3  base linear velocity
        d.qvel[3:6],                                     #  3  base angular velocity
        state.cmd_dir,                                   #  2  commanded direction
        state.cmd_mag[jnp.newaxis],                      #  1  commanded magnitude
    ]).astype(jnp.float32)


# ── Command-direction update ─────────────────────────────────────────────────

def _update_command(state: EnvState, rng: jax.Array) -> EnvState:
    """Smooth OU-like direction/magnitude update — mirrors robot.py._update_command."""
    r1, r2, r3, r4, r5, r6 = jax.random.split(rng, 6)

    # Possibly jump to a new direction target
    new_tgt_angle = jax.random.uniform(r1, minval=-jnp.pi, maxval=jnp.pi)
    tgt_angle = jnp.where(
        jax.random.uniform(r2) < NEW_TARGET_PROB, new_tgt_angle, state.tgt_angle)

    # Possibly freeze magnitude (stand still), possibly resume
    tgt_mag = jnp.where(
        jax.random.uniform(r3) < STILL_PROB, jnp.float32(0.0), state.tgt_mag)
    new_resume_mag = jax.random.uniform(r4, minval=0.3, maxval=1.0)
    tgt_mag = jnp.where(
        (tgt_mag < 0.05) & (jax.random.uniform(r5) < RESUME_PROB),
        new_resume_mag, tgt_mag)

    # Step angle toward target (wrap-aware shortest path)
    diff = tgt_angle - state.cur_angle
    diff = (diff + jnp.pi) % (2.0 * jnp.pi) - jnp.pi
    noise = jax.random.normal(r6, shape=(2,)) * jnp.array([DIR_NOISE, MAG_NOISE])

    cur_angle = (state.cur_angle
                 + jnp.clip(diff, -DIR_CHANGE_SPEED, DIR_CHANGE_SPEED)
                 + noise[0])

    # Step magnitude toward target
    mag_diff = tgt_mag - state.cmd_mag
    cmd_mag = jnp.clip(
        state.cmd_mag + jnp.clip(mag_diff, -MAG_CHANGE_SPEED, MAG_CHANGE_SPEED) + noise[1],
        0.0, 1.0)

    cmd_dir = jnp.array([jnp.cos(cur_angle), jnp.sin(cur_angle)], dtype=jnp.float32)

    return state._replace(
        cmd_dir=cmd_dir, cmd_mag=cmd_mag,
        cur_angle=cur_angle, tgt_angle=tgt_angle, tgt_mag=tgt_mag,
    )


# ── Reward ───────────────────────────────────────────────────────────────────

def _compute_reward(state: EnvState) -> jnp.ndarray:
    """
    Reward structure mirroring mujoco_playground's OP3 joystick environment.

    Key design choices vs previous versions:
    - Exponential velocity tracking provides gradient even at zero velocity.
    - Orientation penalty 5× stronger than before; this is the primary balance
      signal and was the main reason the robot learned to fall strategically.
    - No survival bonus and no terminal fall penalty: the strong per-step
      orientation cost already makes falling expensive without creating a
      stand-still local optimum.
    - Delta-position actions keep deltas small, so action_rate penalty is
      light but still encourages smooth trajectories.
    """
    d           = state.mjx_data
    base_vel_xy = d.qvel[0:2]   # base XY velocity (world frame)
    base_vel_z  = d.qvel[2]     # base vertical velocity
    ang_vel_xy  = d.qvel[3:5]   # base roll / pitch rate
    height      = d.qpos[2]
    qx          = d.qpos[4]
    qy          = d.qpos[5]
    deltas      = state.joint_targets - state.prev_targets

    # 1. Velocity tracking — exponential form provides non-zero gradient
    #    everywhere, including when the robot is standing still.
    #    v_cmd = (cmd_dir × cmd_mag) is the 2-D target velocity vector.
    v_cmd   = state.cmd_dir * state.cmd_mag
    v_err   = jnp.sum((v_cmd - base_vel_xy) ** 2)
    track_r = W_TRACKING * jnp.exp(-v_err / jnp.float32(0.25))

    # 2. Vertical CoM velocity — penalise bouncing gait.
    vert_p = W_LIN_VEL_Z * base_vel_z ** 2

    # 3. Base pitch / roll rate — penalise wobbling upper body.
    ang_p = W_ANG_VEL_XY * jnp.sum(ang_vel_xy ** 2)

    # 4. Orientation — strongly penalise tilt from upright.
    #    up_z = 1 when perfectly upright, 0 when sideways, −1 when inverted.
    #    Penalty = W_ORIENTATION × (1 − up_z): 0 when upright, grows with tilt.
    up_z    = jnp.float32(1.0) - jnp.float32(2.0) * (qx ** 2 + qy ** 2)
    orient_p = W_ORIENTATION * (jnp.float32(1.0) - up_z)

    # 5. Height — Gaussian peak at TARGET_HEIGHT keeps CoM at standing height.
    height_r = W_HEIGHT * (jnp.exp(-jnp.float32(10.0) * (height - TARGET_HEIGHT) ** 2)
                           - jnp.float32(0.5))

    # 6. Torques / energy — penalise large leg joint positions.
    leg_tgts = state.joint_targets[8:20]
    torque_p = W_TORQUES * jnp.sum(leg_tgts ** 2)

    # 7. Action rate — penalise large joint target changes (smooth motion).
    #    With delta-position control these deltas ≈ action × ACTION_SCALE, so
    #    this is naturally small but still discourages jerky commands.
    leg_deltas    = deltas[8:20]
    action_rate_p = W_ACTION_RATE * jnp.sum(leg_deltas ** 2)

    # 8. Gait shaping — alternating single-support when walking,
    #    stable double-support when standing.
    l_z       = d.xpos[_L_FOOT, 2]
    r_z       = d.xpos[_R_FOOT, 2]
    l_contact = (l_z < _FOOT_Z_THRESH).astype(jnp.float32)
    r_contact = (r_z < _FOOT_Z_THRESH).astype(jnp.float32)
    n_contacts = l_contact + r_contact
    is_walking = state.cmd_mag > jnp.float32(0.1)

    gait_walk = jnp.where(
        n_contacts < jnp.float32(0.5), -W_GAIT,
        jnp.where(n_contacts < jnp.float32(1.5), W_GAIT, W_GAIT * jnp.float32(0.2)),
    )
    gait_stand = jnp.where(
        n_contacts < jnp.float32(0.5), -W_GAIT * jnp.float32(0.5),
        jnp.where(n_contacts < jnp.float32(1.5),
                  W_GAIT * jnp.float32(0.1), W_GAIT * jnp.float32(0.5)),
    )
    gait_r = jnp.where(is_walking, gait_walk, gait_stand)

    # Anti-symmetric hip pitch — reward alternating leg motion when walking.
    l_hip_p   = state.joint_targets[10]
    r_hip_p   = state.joint_targets[16]
    antisym_p = jnp.where(
        is_walking,
        W_GAIT * jnp.float32(0.7) * (l_hip_p + r_hip_p) ** 2,
        jnp.float32(0.0),
    )

    return (track_r - vert_p - ang_p - orient_p
            + height_r - torque_p - action_rate_p
            + gait_r - antisym_p)


# ── Termination ──────────────────────────────────────────────────────────────

def _is_done(state: EnvState) -> jnp.ndarray:
    d   = state.mjx_data
    qx  = d.qpos[4]
    qy  = d.qpos[5]
    up_z = 1.0 - 2.0 * (qx ** 2 + qy ** 2)
    return (
        (d.qpos[2] < MIN_HEIGHT)
        | (up_z < 0.5)
        | (state.step_count >= MAX_STEPS)
    )


# ── Reset ────────────────────────────────────────────────────────────────────

def reset(rng: jax.Array) -> tuple[EnvState, jnp.ndarray]:
    """
    Reset a single environment.
    Starts from the default MuJoCo pose and adds small random perturbations
    so every environment starts in a slightly different configuration.
    """
    r1, r2, r3, r4, r5 = jax.random.split(rng, 5)

    # Perturb joint positions to diversify initial states
    joint_perturb = jax.random.uniform(r1, (N_JOINTS,), minval=-0.05, maxval=0.05)
    new_qpos = _template.qpos.at[7:27].add(joint_perturb)

    # Small initial velocity noise
    vel_perturb = jax.random.normal(r2, (_template.qvel.shape[0],)) * 0.02

    data = _template.replace(qpos=new_qpos, qvel=vel_perturb)

    # Random direction command
    cur_angle = jax.random.uniform(r3, minval=-jnp.pi, maxval=jnp.pi)
    tgt_angle = jax.random.uniform(r4, minval=-jnp.pi, maxval=jnp.pi)
    tgt_mag   = jax.random.uniform(r5)

    state = EnvState(
        mjx_data      = data,
        joint_targets = jnp.zeros(N_JOINTS, dtype=jnp.float32),
        prev_targets  = jnp.zeros(N_JOINTS, dtype=jnp.float32),
        cmd_dir       = jnp.array([jnp.cos(cur_angle), jnp.sin(cur_angle)],
                                   dtype=jnp.float32),
        cmd_mag       = (tgt_mag * 0.5).astype(jnp.float32),
        cur_angle     = cur_angle.astype(jnp.float32),
        tgt_angle     = tgt_angle.astype(jnp.float32),
        tgt_mag       = tgt_mag.astype(jnp.float32),
        step_count    = jnp.int32(0),
    )

    return state, _get_obs(state)


# ── Step ─────────────────────────────────────────────────────────────────────

def step(
    state:  EnvState,
    action: jnp.ndarray,   # (N_LEG_JOINTS,) = (12,) in [-1, 1]
    rng:    jax.Array,
) -> tuple[EnvState, jnp.ndarray, jnp.ndarray, jnp.ndarray]:
    """
    Advance a single environment by one control step (ACTION_REPEAT sim steps).

    Delta-position control: action is added to the current leg joint positions
    (scaled by ACTION_SCALE).  Upper body (head + arms, indices 0–7) is locked
    at 0 rad.  Returns (new_state, obs, reward, done).
    """
    prev_targets = state.joint_targets

    # Accumulate delta onto leg joints; clamp to valid range.
    leg_targets = jnp.clip(
        state.joint_targets[8:20] + action * ACTION_SCALE,
        -jnp.pi, jnp.pi,
    ).astype(jnp.float32)

    # Upper body locked at default (0 rad); policy only moves legs.
    joint_targets = jnp.concatenate([
        jnp.zeros(N_UPPER_JOINTS, dtype=jnp.float32),
        leg_targets,
    ])

    # Apply targets and run physics for ACTION_REPEAT steps
    data = state.mjx_data.replace(ctrl=joint_targets)

    def _sim_step(d: mjx.Data, _) -> tuple[mjx.Data, None]:
        return mjx.step(_mjx_model, d), None

    data, _ = jax.lax.scan(_sim_step, data, None, length=ACTION_REPEAT)

    new_state = state._replace(
        mjx_data      = data,
        joint_targets = joint_targets,
        prev_targets  = prev_targets,
        step_count    = state.step_count + 1,
    )
    new_state = _update_command(new_state, rng)

    reward = _compute_reward(new_state)
    done   = _is_done(new_state)
    obs    = _get_obs(new_state)

    return new_state, obs, reward, done


# ── Autoreset wrapper ─────────────────────────────────────────────────────────

def step_and_autoreset(
    state:  EnvState,
    action: jnp.ndarray,
    rng:    jax.Array,
) -> tuple[EnvState, jnp.ndarray, jnp.ndarray, jnp.ndarray]:
    """
    Step the environment and automatically reset done episodes.

    This is the standard JAX-RL pattern for keeping static array shapes
    across all parallel environments: always compute a reset candidate,
    then select with jnp.where(done, …).

    Note: next_obs is the first obs of the new episode when done=True.
          This is fine for off-policy SAC because the Bellman target ignores
          next_obs when done=True anyway.
    """
    rng, step_rng, reset_rng = jax.random.split(rng, 3)

    new_state, obs, reward, done = step(state, action, step_rng)
    reset_state, reset_obs       = reset(reset_rng)

    # Conditionally replace with reset state for done environments
    final_state = jax.tree_util.tree_map(
        lambda r, s: jnp.where(done, r, s),
        reset_state, new_state,
    )
    final_obs = jnp.where(done, reset_obs, obs)

    return final_state, final_obs, reward, done


# ── JIT-compiled, vectorised entry points ────────────────────────────────────
# Import these in train_sac.py for maximum throughput.

v_reset         = jax.jit(jax.vmap(reset))
v_step          = jax.jit(jax.vmap(step))
v_step_autoreset = jax.jit(jax.vmap(step_and_autoreset))


# ── Quick smoke test ─────────────────────────────────────────────────────────
if __name__ == '__main__':
    N = 8
    rng  = jax.random.PRNGKey(0)
    keys = jax.random.split(rng, N)

    print('Compiling v_reset …', end=' ', flush=True)
    states, obs = v_reset(keys)
    print(f'done.  obs shape: {obs.shape}')   # (8, 54)

    actions = jnp.zeros((N, N_LEG_JOINTS))
    rngs    = jax.random.split(rng, N)

    print('Compiling v_step_autoreset …', end=' ', flush=True)
    states, next_obs, rewards, dones = v_step_autoreset(states, actions, rngs)
    print(f'done.  rewards: {rewards}')

    print('MJX environment OK.')

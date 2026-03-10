import mujoco
import numpy as np
from mujoco import viewer

# Actuator layout (20 total):
#  0  head_pan         8  l_hip_yaw       14  r_hip_yaw
#  1  head_tilt        9  l_hip_roll      15  r_hip_roll
#  2  l_sho_pitch     10  l_hip_pitch     16  r_hip_pitch
#  3  l_sho_roll      11  l_knee          17  r_knee
#  4  l_el            12  l_ank_pitch     18  r_ank_pitch
#  5  r_sho_pitch     13  l_ank_roll      19  r_ank_roll
#  6  r_sho_roll
#  7  r_el


class RobotEnv:
    # ------------------------------------------------------------------ sizes
    N_JOINTS      = 20
    N_LEG_JOINTS  = 12   # joints controlled by policy (indices 8–19)
    N_UPPER_JOINTS = 8   # head + arms, locked at 0

    # Obs: joint_pos(20) + joint_vel(20) + height(1) + quat(4) +
    #      base_linvel(3) + base_angvel(3) + cmd_dir(2) + cmd_mag(1) = 54
    OBS_DIM = 54

    # --------------------------------------------------------- robot geometry
    TARGET_HEIGHT = 0.27    # ideal standing height (m)
    MIN_HEIGHT    = 0.12    # below this → episode over (robot fell)

    # Number of MuJoCo sim steps per control step (0.002 s each → 125 Hz ctrl)
    ACTION_REPEAT = 4

    # Delta-position action scale (rad per control step)
    ACTION_SCALE  = 0.3

    # --------------------------------------------------------- reward weights
    W_TRACKING    = 1.5    # exponential velocity-tracking reward
    W_LIN_VEL_Z  = 2.0    # penalise vertical CoM bounce
    W_ANG_VEL_XY = 0.05   # penalise pitch/roll rate
    W_ORIENTATION = 5.0    # penalise tilt (was 0.8 — far too weak)
    W_HEIGHT      = 0.5    # Gaussian peak at TARGET_HEIGHT
    W_TORQUES     = 0.0002 # leg joint magnitude (energy)
    W_ACTION_RATE = 0.01   # leg joint delta (smooth actions)
    W_GAIT        = 0.4    # alternating bipedal foot contact

    # ----------------------------------------- training command dynamics
    DIR_CHANGE_SPEED = 0.025
    MAG_CHANGE_SPEED = 0.015
    DIR_NOISE        = 0.008
    MAG_NOISE        = 0.005
    NEW_TARGET_PROB  = 0.005
    STILL_PROB       = 0.003
    RESUME_PROB      = 0.010

    MAX_STEPS = 1000

    # ------------------------------------------------------------------ init
    def __init__(self, xml_file: str, training: bool = True):
        self.model = mujoco.MjModel.from_xml_path(xml_file)
        self.data  = mujoco.MjData(self.model)
        self.training = training

        self.n_joints = self.model.nu   # 20
        self.obs_dim  = self.OBS_DIM    # 54

        # Current position targets and their previous values (for jerk reward)
        self.joint_targets = np.zeros(self.n_joints, dtype=np.float32)
        self.prev_targets   = np.zeros(self.n_joints, dtype=np.float32)

        # Direction command
        self.cmd_direction = np.array([1.0, 0.0], dtype=np.float32)
        self.cmd_magnitude = 0.0

        # Internal state for smooth training command updates
        self._cur_angle  = 0.0
        self._tgt_angle  = 0.0
        self._tgt_mag    = 0.0

        self.step_count = 0
        self.viewer     = None

        # Body IDs for foot-contact detection
        self._l_foot_body = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_BODY, 'l_ank_roll_link')
        self._r_foot_body = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_BODY, 'r_ank_roll_link')

    # ----------------------------------------------------------------- reset
    def reset(self, cmd_direction=None, cmd_magnitude=None) -> np.ndarray:
        mujoco.mj_resetData(self.model, self.data)
        self.joint_targets[:] = 0.0
        self.prev_targets[:]  = 0.0
        self.step_count = 0

        if cmd_direction is not None:
            norm = np.linalg.norm(cmd_direction)
            self.cmd_direction = (
                (cmd_direction / norm).astype(np.float32) if norm > 1e-6
                else np.array([1.0, 0.0], dtype=np.float32)
            )
            self.cmd_magnitude = float(np.clip(cmd_magnitude or 0.0, 0.0, 1.0))
            self._cur_angle = float(np.arctan2(self.cmd_direction[1], self.cmd_direction[0]))
            self._tgt_angle = self._cur_angle
            self._tgt_mag   = self.cmd_magnitude
        else:
            self._cur_angle = float(np.random.uniform(-np.pi, np.pi))
            self._tgt_angle = float(np.random.uniform(-np.pi, np.pi))
            self._tgt_mag   = float(np.random.uniform(0.0, 1.0))
            self.cmd_direction = np.array(
                [np.cos(self._cur_angle), np.sin(self._cur_angle)], dtype=np.float32)
            self.cmd_magnitude = float(np.random.uniform(0.0, max(self._tgt_mag, 0.01)))

        return self._get_obs()

    # ------------------------------------------------------------------ step
    def step(self, action: np.ndarray):
        """
        action : float array (N_LEG_JOINTS,) = (12,) in [-1, 1]
                 Delta-position control: added to current leg joint targets
                 (scaled by ACTION_SCALE).  Upper body locked at 0 rad.
        Returns: obs, reward, done, info
        """
        self.prev_targets[:] = self.joint_targets

        # Accumulate delta onto leg joints (indices 8–19); clamp to valid range.
        leg_targets = np.clip(
            self.joint_targets[8:20] + action * self.ACTION_SCALE,
            -np.pi, np.pi,
        ).astype(np.float32)

        # Upper body stays at 0; only legs are driven by the policy.
        self.joint_targets = np.concatenate([
            np.zeros(self.N_UPPER_JOINTS, dtype=np.float32),
            leg_targets,
        ])

        self.data.ctrl[:] = self.joint_targets
        for _ in range(self.ACTION_REPEAT):
            mujoco.mj_step(self.model, self.data)

        self.step_count += 1

        if self.training:
            self._update_command()

        deltas = self.joint_targets - self.prev_targets
        obs    = self._get_obs()
        reward = self._compute_reward(deltas)
        done   = self._is_done()
        info   = {
            'cmd_direction': self.cmd_direction.copy(),
            'cmd_magnitude': self.cmd_magnitude,
            'base_height':   float(self.data.qpos[2]),
        }
        return obs, reward, done, info

    # ----------------------------------------- training command dynamics
    def _update_command(self):
        if np.random.random() < self.NEW_TARGET_PROB:
            self._tgt_angle = float(np.random.uniform(-np.pi, np.pi))
        if np.random.random() < self.STILL_PROB:
            self._tgt_mag = 0.0
        elif self._tgt_mag < 0.05 and np.random.random() < self.RESUME_PROB:
            self._tgt_mag = float(np.random.uniform(0.3, 1.0))

        diff = self._tgt_angle - self._cur_angle
        diff = (diff + np.pi) % (2.0 * np.pi) - np.pi
        self._cur_angle += float(np.clip(diff, -self.DIR_CHANGE_SPEED, self.DIR_CHANGE_SPEED))
        self._cur_angle += float(np.random.normal(0.0, self.DIR_NOISE))

        mag_diff = self._tgt_mag - self.cmd_magnitude
        self.cmd_magnitude = float(np.clip(
            self.cmd_magnitude
            + float(np.clip(mag_diff, -self.MAG_CHANGE_SPEED, self.MAG_CHANGE_SPEED))
            + float(np.random.normal(0.0, self.MAG_NOISE)),
            0.0, 1.0,
        ))
        self.cmd_direction = np.array(
            [np.cos(self._cur_angle), np.sin(self._cur_angle)], dtype=np.float32)

    # ------------------------------------------------------ observation
    def _get_obs(self) -> np.ndarray:
        return np.concatenate([
            self.data.qpos[7:27],
            self.data.qvel[6:26],
            self.data.qpos[2:3],
            self.data.qpos[3:7],
            self.data.qvel[0:3],
            self.data.qvel[3:6],
            self.cmd_direction,
            np.array([self.cmd_magnitude], dtype=np.float32),
        ]).astype(np.float32)

    # --------------------------------------------------- foot contacts
    def _get_foot_contacts(self) -> tuple[bool, bool]:
        left = False
        right = False
        for i in range(self.data.ncon):
            c  = self.data.contact[i]
            b1 = int(self.model.geom_bodyid[c.geom1])
            b2 = int(self.model.geom_bodyid[c.geom2])
            if b1 == self._l_foot_body or b2 == self._l_foot_body:
                left = True
            if b1 == self._r_foot_body or b2 == self._r_foot_body:
                right = True
        return left, right

    # ------------------------------------------------------- reward
    def _compute_reward(self, deltas: np.ndarray) -> float:
        base_vel_xy = self.data.qvel[0:2]
        base_vel_z  = float(self.data.qvel[2])
        ang_vel_xy  = self.data.qvel[3:5]
        height      = float(self.data.qpos[2])
        qx = float(self.data.qpos[4])
        qy = float(self.data.qpos[5])

        # 1. Velocity tracking — exponential, gradient everywhere.
        v_cmd = self.cmd_direction * self.cmd_magnitude
        v_err = float(np.sum((v_cmd - base_vel_xy) ** 2))
        reward = self.W_TRACKING * float(np.exp(-v_err / 0.25))

        # 2. Vertical CoM velocity — penalise bouncing.
        reward -= self.W_LIN_VEL_Z * base_vel_z ** 2

        # 3. Base pitch/roll rate — penalise wobbling.
        reward -= self.W_ANG_VEL_XY * float(np.sum(ang_vel_xy ** 2))

        # 4. Orientation — strong upright penalty.
        up_z = 1.0 - 2.0 * (qx * qx + qy * qy)
        reward -= self.W_ORIENTATION * (1.0 - up_z)

        # 5. Height reward (Gaussian peaked at TARGET_HEIGHT).
        height_err = height - self.TARGET_HEIGHT
        reward += self.W_HEIGHT * (float(np.exp(-10.0 * height_err ** 2)) - 0.5)

        # 6. Torques / energy.
        leg_tgts = self.joint_targets[8:20]
        reward -= self.W_TORQUES * float(np.sum(leg_tgts ** 2))

        # 7. Action rate — smooth joint trajectories.
        leg_deltas = deltas[8:20]
        reward -= self.W_ACTION_RATE * float(np.sum(leg_deltas ** 2))

        # 8. Gait shaping — alternating single support when walking.
        left_contact, right_contact = self._get_foot_contacts()
        n_contacts = int(left_contact) + int(right_contact)
        is_walking = self.cmd_magnitude > 0.1

        if is_walking:
            if n_contacts == 0:
                reward -= self.W_GAIT
            elif n_contacts == 1:
                reward += self.W_GAIT
            else:
                reward += self.W_GAIT * 0.2

            l_hip_p = float(self.joint_targets[10])
            r_hip_p = float(self.joint_targets[16])
            reward -= self.W_GAIT * 0.7 * (l_hip_p + r_hip_p) ** 2
        else:
            if n_contacts == 0:
                reward -= self.W_GAIT * 0.5
            elif n_contacts == 1:
                reward += self.W_GAIT * 0.1
            else:
                reward += self.W_GAIT * 0.5

        return reward

    # ---------------------------------------------------- termination
    def _is_done(self) -> bool:
        if self.step_count >= self.MAX_STEPS:
            return True
        if float(self.data.qpos[2]) < self.MIN_HEIGHT:
            return True
        if np.any(np.isnan(self.data.qpos)) or np.any(np.isnan(self.data.qvel)):
            return True
        qx = float(self.data.qpos[4])
        qy = float(self.data.qpos[5])
        if 1.0 - 2.0 * (qx * qx + qy * qy) < 0.5:
            return True
        return False

    # ------------------------------------------ external command setter
    def set_command(self, direction: np.ndarray, magnitude: float):
        """Used during play/testing to drive the direction command."""
        norm = np.linalg.norm(direction)
        if norm > 1e-6:
            self.cmd_direction = (direction / norm).astype(np.float32)
        self.cmd_magnitude = float(np.clip(magnitude, 0.0, 1.0))

    # --------------------------------------------------------- rendering
    def render(self):
        if self.viewer is None:
            self.viewer = viewer.launch_passive(self.model, self.data)
        self.viewer.sync()

    def close(self):
        if self.viewer is not None:
            self.viewer.close()
            self.viewer = None


# ------------------------------------------------------------------ smoke test
if __name__ == '__main__':
    env = RobotEnv('robotis_op3/scene_train.xml', training=True)
    obs = env.reset()
    print(f'obs_dim  : {env.obs_dim}')
    print(f'n_joints : {env.n_joints}')

    total_reward = 0.0
    for i in range(500):
        env.render()
        # SAC outputs tanh-squashed actions in [-1, 1]
        action = np.random.uniform(-1.0, 1.0, env.n_joints).astype(np.float32)
        obs, reward, done, info = env.step(action)
        total_reward += reward
        if done:
            print(f'Done at step {i}  total={total_reward:.2f}  h={info["base_height"]:.3f}')
            obs = env.reset()
            total_reward = 0.0

    env.close()

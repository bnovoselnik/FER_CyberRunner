"""
A MuJoCo simulation of the CyberRunner with the same Gym interface as the real robot (CyberrunnerGym).

The simulated environment inherits everything that defines the task from CyberrunnerGym: observation and action
spaces, the path, observation normalization, reward, success / off-path / cheating / max-steps termination, and the
2D layout rendering. Only the connection to the robot is replaced: instead of ROS messages from the state estimator
and to the Dynamixel servos, it steps the MuJoCo model in cyberrunner_mujoco/cyberrunner.xml.

Differences from the real robot to keep in mind:
- Falling into a hole is detected geometrically (ball centre within hole_radius of a hole centre), because MuJoCo
  collides the ball with the convex hull of the board mesh and the ball would otherwise roll over the holes.
- The plate angles (alpha, beta) come straight from the simulated joints and the ball position is exact:
  no camera noise, no detection dropouts, no latency.
- As on the real robot, an action is a relative current command: +/-1 is +/-max_current mA of Goal Current
  (200 mA, from CyberrunnerGym) for a current-controlled DYNAMIXEL XL330-M077-T. The model turns current into plate
  torque with the datasheet torque constant, and this class applies the servo's speed-torque limit at 5 V each
  physics step. Rotor inertia and gearbox friction are reflected to the plate as joint armature and frictionloss.
  See the "tilt" default class and the custom numerics in cyberrunner.xml for the values and where they come from.
- The knob mechanism's ratio (servo rotation per plate rotation, knob_ratio in the model) has not been measured,
  and the rotor inertia and gearbox friction are estimates; masses come from the CAD geometry and nominal densities.
  Nothing has been fitted to the real robot.
- The sign convention (+action[0] -> +alpha, +action[1] -> +beta) follows the estimator's angle definitions, not
  measurements of the mounted motors, which don't exist yet. The servo's internal current loop, the serial bus
  and the camera add latency on the real robot that the simulation doesn't model.

Requires the ROS environment to be sourced (for the path file in the package's share directory) and `mujoco`.
The model file is found next to this package in the source tree (colcon --symlink-install), or set
CYBERRUNNER_MUJOCO_XML to its path.
"""
import os
import time
from pathlib import Path
from typing import Optional

import gymnasium as gym
import mujoco
import numpy as np

from cyberrunner_dreamer import cyberrunner_layout
from cyberrunner_dreamer.env import CyberrunnerGym


def default_model_path() -> Path:
    """Locate cyberrunner_mujoco/cyberrunner.xml."""
    from_env = os.environ.get("CYBERRUNNER_MUJOCO_XML")
    if from_env:
        return Path(from_env)
    # With colcon --symlink-install this resolves into the source tree: <repo>/cyberrunner_dreamer/cyberrunner_dreamer/
    return Path(__file__).resolve().parents[2] / "cyberrunner_mujoco" / "cyberrunner.xml"


class CyberrunnerSimGym(CyberrunnerGym):
    # The model is in centimetres, the layout and observations in metres
    CM_PER_M = 100.0
    # The ball subimage covers 64 mm x 64 mm of the board at 1 px/mm, as in the real state estimator
    SUBIMG_SIZE = 64
    SUBIMG_CAM_HEIGHT = 10.0   # cm above the board surface (the camera is orthographic, so this only affects clipping)

    def __init__(
        self,
        render_mode: Optional[str] = None,
        layout=cyberrunner_layout.cyberrunner_hard_layout,
        model_path=None,
        control_hz: float = 60.0,
        hole_radius: float = 0.0075,
        start_noise: float = 0.002,
        render_image: bool = True,
        **kwargs,
    ):
        """
        Args:
            render_mode: None, "human" or "rgb_array" (the 2D layout view of CyberrunnerGym)
            layout: The maze layout; its holes are used for hole detection
            model_path: The MJCF file to load (default: see default_model_path)
            control_hz: Rate of step() calls in simulated time (the real robot runs at ~55-60 Hz)
            hole_radius: The ball falls into a hole when its centre is closer than this to the hole centre (m)
            start_noise: The start position is randomized by up to this much in x and y (m)
            render_image: Render the 64x64 ball subimage. Set False for a faster run with an all-black image
            **kwargs: Passed on to CyberrunnerGym (num_rel_path, reward_on_fail, reward_on_goal, ...)
        """
        # These are needed by _init_io, which CyberrunnerGym.__init__ calls at its end
        self.model_path = Path(model_path) if model_path is not None else default_model_path()
        self.control_hz = control_hz
        self.hole_radius = hole_radius
        self.start_noise = start_noise
        self.render_image = render_image
        self.holes = np.asarray(layout["holes"], dtype=np.float64)
        self.in_hole = False

        kwargs.pop("send_actions", None)   # There is nothing to send actions to
        super().__init__(render_mode=render_mode, layout=layout, send_actions=False, **kwargs)

    # ------------------------------------------------------------------------------------------------------------------
    # Replacements for the robot I/O of CyberrunnerGym
    # ------------------------------------------------------------------------------------------------------------------

    def _init_io(self):
        """Load the MuJoCo model instead of connecting to ROS."""
        if not self.model_path.is_file():
            raise FileNotFoundError(
                f"MuJoCo model not found at {self.model_path}. Set CYBERRUNNER_MUJOCO_XML to cyberrunner.xml."
            )

        # Add an orthographic camera looking straight down at the board, which we move above the ball for the subimage
        spec = mujoco.MjSpec.from_file(str(self.model_path))
        spec.body("board").add_camera(
            name="ball_cam",
            pos=[0.0, 0.0, self.SUBIMG_CAM_HEIGHT],
            proj=mujoco.mjtProjection.mjPROJ_ORTHOGRAPHIC,
            fovy=self.SUBIMG_SIZE / 10.0,   # For an orthographic camera, fovy is the visible height (cm)
        )
        self.model = spec.compile()
        self.data = mujoco.MjData(self.model)
        m = self.model

        self.n_substeps = max(1, round(1.0 / (self.control_hz * m.opt.timestep)))
        self.dt = self.n_substeps * m.opt.timestep

        self._board_id = m.body("board").id
        self._ball_id = m.body("ball").id
        self._ball_qpos = m.jnt_qposadr[m.joint("ball_joint").id]
        self._ball_qvel = m.jnt_dofadr[m.joint("ball_joint").id]
        self._ball_r = float(m.geom_size[m.body_geomadr[self._ball_id]][0])
        self._x_rot_qpos = m.jnt_qposadr[m.joint("x_rot").id]    # beta: rotation about +X
        self._y_rot_qpos = m.jnt_qposadr[m.joint("y_rot").id]    # alpha: rotation about -Y, so alpha = -y_rot
        self._x_rot_dof = m.jnt_dofadr[m.joint("x_rot").id]
        self._y_rot_dof = m.jnt_dofadr[m.joint("y_rot").id]
        self._act_alpha = m.actuator("tilt_x").id                # Drives y_rot
        self._act_beta = m.actuator("tilt_y").id                 # Drives x_rot
        self._cam_id = m.camera("ball_cam").id

        # Servo parameters (XL330-M077-T datasheet values at 5 V, and the knob mechanism's ratio) from the model
        def numeric(name):
            return float(m.numeric(name).data[0])
        self.knob_ratio = numeric("knob_ratio")
        self.stall_current = numeric("xl330_stall_current")    # mA
        self.no_load_speed = numeric("xl330_no_load_speed")    # rad/s at the servo shaft
        self.current_limit = numeric("xl330_current_limit")    # mA
        # Plate torque per mA in model units (g*cm^2/s^2; 1 N*m = 1e7): N*m/mA at the servo shaft, times the knob ratio
        torque_per_ma = numeric("xl330_stall_torque") / self.stall_current * 1e7 * self.knob_ratio
        for act in (self._act_alpha, self._act_beta):
            if not np.isclose(m.actuator_gear[act, 0], torque_per_ma, rtol=0.01):
                raise ValueError(f"Actuator gear {m.actuator_gear[act, 0]:.0f} in {self.model_path.name} does not match "
                                 f"the drive parameters (expected {torque_per_ma:.0f}). Update the 'tilt' class.")
        self._joint_dof = {self._act_alpha: self._y_rot_dof, self._act_beta: self._x_rot_dof}
        self._current_cmd = np.zeros(m.nu)    # Goal Current per actuator (mA), in joint direction

        self._img_renderer = None
        if self.render_image:
            self._img_renderer = mujoco.Renderer(m, self.SUBIMG_SIZE, self.SUBIMG_SIZE)

    def _reset_board(self):
        """Level the board and put the ball (at rest) near the start of the path."""
        mujoco.mj_resetData(self.model, self.data)
        self._current_cmd[:] = 0.0
        start = self.p.points[0] + self.np_random.uniform(-self.start_noise, self.start_noise, size=2)
        self.place_ball(start)
        self.in_hole = False

    def _send_action(self, action):
        """Convert a relative action in [-1, 1]^2 to Goal Current commands (mA), as CyberrunnerGym does for the servos."""
        i = np.clip(np.asarray(action, dtype=np.float64), -1.0, 1.0) * self.max_current
        self._current_cmd[self._act_alpha] = -i[0]   # alpha = -y_rot
        self._current_cmd[self._act_beta] = i[1]

    def _apply_motor_limits(self):
        """
        Set the actuator currents: the commanded Goal Current, limited by what the servo can drive at its present speed.

        In current control mode the servo drives the commanded current until the back-EMF leaves too little of the
        5 V supply. The DC motor line through the datasheet's stall and no-load points gives the reachable range:
        stall_current * (-1 - w / w0) <= i <= stall_current * (1 - w / w0), w being the servo shaft speed.
        """
        d = self.data
        for act, dof in self._joint_dof.items():
            w = d.qvel[dof] * self.knob_ratio / self.no_load_speed
            hi = min(self.current_limit, self.stall_current * (1.0 - w))
            lo = max(-self.current_limit, self.stall_current * (-1.0 - w))
            d.ctrl[act] = min(max(self._current_cmd[act], lo), hi)

    def _get_obs(self):
        """Advance the simulation by one control period and return the (not yet normalized) observation."""
        for _ in range(self.n_substeps):
            self._apply_motor_limits()
            mujoco.mj_step(self.model, self.data)
        mujoco.mj_forward(self.model, self.data)   # Bring positions up to date with the last integration step

        ball_xy = self.ball_position()
        states = np.array([self.alpha, self.beta, ball_xy[0], ball_xy[1]])
        self.in_hole = bool(len(self.holes)) and \
            bool(np.min(np.linalg.norm(self.holes - ball_xy, axis=1)) < self.hole_radius)

        # The real environment reports the ball as missing once it drops into a hole
        self.ball_detected = not self.in_hole
        rel_path = self.p.get_rel_path(states[2:], self.num_rel_path, 60).flatten()
        self.obs = {"states": states, "goal": rel_path, "image": self._ball_subimage(ball_xy)}
        return self.obs.copy()

    # ------------------------------------------------------------------------------------------------------------------
    # Gym methods
    # ------------------------------------------------------------------------------------------------------------------

    def reset(self, *, seed=None, options=None):
        """Start a new episode. Unlike the real robot, there is no waiting for the ball to be put back."""
        gym.Env.reset(self, seed=seed)   # Seeds self.np_random; skips CyberrunnerGym.reset, which waits for the ball

        self.episodes += 1
        self.steps = 0
        self.accum_reward = 0.0
        self.progress = 0
        self.success = False
        self.off_path = False

        self._reset_board()
        obs = self._get_obs()
        self.prev_path_pos = self.p.closest_point(obs["states"][2:4])[0]

        self._normalize_obs(obs)
        obs["progress"] = np.asarray([1 + self.prev_path_pos], dtype=np.float32)
        obs["log_reward"] = np.array([0], dtype=np.float32)

        # CyberrunnerGym.step warns if it is called at under 55 Hz of wall-clock time; start its window now
        self.recent_steps = 0
        self.start_time = time.time()

        if self.render_mode == "human":
            self.render()
        return obs, {}

    def step(self, action):
        obs, reward, terminated, truncated, info = super().step(action)
        info = dict(info, in_hole=self.in_hole, success=self.success, off_path=self.off_path,
                    path_pos=int(self.prev_path_pos), path_fraction=self.path_fraction)
        return obs, reward, terminated, truncated, info

    def _get_done(self, obs):
        if self.in_hole:
            return True, False, "BALL FELL INTO A HOLE"
        return super()._get_done(obs)

    def close(self):
        if self._img_renderer is not None:
            self._img_renderer.close()
            self._img_renderer = None
        super().close()

    # ------------------------------------------------------------------------------------------------------------------
    # Simulation state helpers
    # ------------------------------------------------------------------------------------------------------------------

    @property
    def alpha(self) -> float:
        """Tilt of the long (x) axis in rad, about -Y."""
        return float(-self.data.qpos[self._y_rot_qpos])

    @property
    def beta(self) -> float:
        """Tilt of the short (y) axis in rad, about +X."""
        return float(self.data.qpos[self._x_rot_qpos])

    @property
    def alpha_rate(self) -> float:
        """d(alpha)/dt in rad/s."""
        return float(-self.data.qvel[self._y_rot_dof])

    @property
    def beta_rate(self) -> float:
        """d(beta)/dt in rad/s."""
        return float(self.data.qvel[self._x_rot_dof])

    @property
    def motor_currents(self) -> np.ndarray:
        """The currents (mA) the servos drive at the moment, after the speed-torque limit: (alpha servo, beta servo)."""
        return np.array([-self.data.ctrl[self._act_alpha], self.data.ctrl[self._act_beta]])

    @property
    def path_fraction(self) -> float:
        """How far along the path the ball has got (0 to 1), or 0 when off the path."""
        return max(0, int(self.prev_path_pos)) / (self.p.num_points - 1)

    def _ball_in_board_frame(self) -> np.ndarray:
        """Ball centre in the board body frame (cm). Origin: lower-left corner of the playing surface."""
        R = self.data.xmat[self._board_id].reshape(3, 3)
        return R.T @ (self.data.xpos[self._ball_id] - self.data.xpos[self._board_id])

    def ball_position(self) -> np.ndarray:
        """Ball (x, y) in metres, in the layout frame used by the path and the observations."""
        return self._ball_in_board_frame()[:2] / self.CM_PER_M

    def place_ball(self, xy, velocity=(0.0, 0.0)):
        """Put the ball on the board surface at layout position xy (m), with a velocity in board coordinates (m/s)."""
        m, d = self.model, self.data
        mujoco.mj_kinematics(m, d)
        R = d.xmat[self._board_id].reshape(3, 3)
        local = np.array([xy[0] * self.CM_PER_M, xy[1] * self.CM_PER_M, self._ball_r + 0.01])
        d.qpos[self._ball_qpos:self._ball_qpos + 3] = d.xpos[self._board_id] + R @ local
        d.qpos[self._ball_qpos + 3:self._ball_qpos + 7] = [1.0, 0.0, 0.0, 0.0]
        d.qvel[self._ball_qvel:self._ball_qvel + 6] = 0.0
        d.qvel[self._ball_qvel:self._ball_qvel + 3] = R @ np.array([velocity[0], velocity[1], 0.0]) * self.CM_PER_M
        mujoco.mj_forward(m, d)

    def _ball_subimage(self, ball_xy) -> np.ndarray:
        """A 64x64 grayscale top view of the board around the ball (1 px/mm, +x right, +y up), like the estimator's."""
        if self._img_renderer is None:
            return np.zeros((self.SUBIMG_SIZE, self.SUBIMG_SIZE, 1), dtype=np.uint8)

        m, d = self.model, self.data
        m.cam_pos[self._cam_id] = [ball_xy[0] * self.CM_PER_M, ball_xy[1] * self.CM_PER_M, self.SUBIMG_CAM_HEIGHT]
        mujoco.mj_camlight(m, d)   # Recompute the camera pose from the updated cam_pos

        self._img_renderer.update_scene(d, camera=self._cam_id)
        self._img_renderer.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = False   # 3x faster, and the real view is lit from above
        rgb = self._img_renderer.render()
        return rgb.mean(axis=-1, keepdims=True).astype(np.uint8)

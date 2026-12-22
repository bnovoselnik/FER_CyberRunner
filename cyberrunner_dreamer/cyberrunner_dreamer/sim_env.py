"""
A MuJoCo simulation of the CyberRunner with the same Gym interface as the real robot (CyberrunnerGym).

The simulated environment inherits everything that defines the task from CyberrunnerGym: observation and action
spaces, the path, observation normalization, reward, success / off-path / cheating / max-steps termination, and the
2D layout rendering. Only the connection to the robot is replaced: instead of ROS messages from the state estimator
and to the Dynamixel servos, it steps the MuJoCo model in cyberrunner_mujoco/cyberrunner.xml.

Differences from the real robot to keep in mind:
- Falling into a hole is detected geometrically (ball centre within hole_radius of a hole centre), because MuJoCo
  collides the ball with the convex hull of the board mesh and the ball would otherwise roll over the holes.
- Sensing is ideal by default: the observation is the exact, current ball position and plate angles. An optional
  sensor model (obs_delay, action_delay, pos_noise, angle_noise, dropout_prob; REALISTIC_SENSING has values
  measured on or estimated for the real robot) makes the observation what the state estimator would report:
  delayed, noisy, and occasionally missing. As in CyberrunnerGym, everything the agent gets (states, path, ball
  image) and the reward and termination are computed from that observation, not from the true state.
- As on the real robot, an action is a relative current command: +/-1 is +/-max_current mA of Goal Current
  (100 mA, from CyberrunnerGym; less near the lower alpha stop) for a current-controlled DYNAMIXEL XL330-M077-T. The model turns current into plate
  torque with the datasheet torque constant, and this class applies the servo's speed-torque limit at 5 V each
  physics step, and lowers the dry friction while the servo turns (stick-slip).
  See the "tilt" default class and the custom numerics in cyberrunner.xml for the values and where they come from.
- The knob ratios (servo rotation per plate rotation), tilt ranges, drive inertia and friction were measured on or
  fitted to the robot on 2026-12-22. Masses come from the CAD geometry and nominal densities.
- Not modelled: the elastic cords between the servos and the plate, which can slip, and which may be why the real
  alpha axis follows its servo later than beta does (by up to ~30 ms).
- The sign convention (+action[0] -> +alpha, +action[1] -> +beta) is that of the robot (checked on 2026-12-22).

Requires the ROS environment to be sourced (for the path file in the package's share directory) and `mujoco`.
The model file is found next to this package in the source tree (colcon --symlink-install), or set
CYBERRUNNER_MUJOCO_XML to its path.
"""
import collections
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


SENSOR_KEYS = ("obs_delay", "action_delay", "pos_noise", "angle_noise", "dropout_prob")


def add_sensor_args(parser):
    """Add the command-line options of the sensor model (--realistic, --obs-delay, ...) to an argparse parser."""
    sensing = parser.add_argument_group("sensor model")
    sensing.add_argument("--realistic", action="store_true",
                         help="Delayed, noisy sensing like the real robot (CyberrunnerSimGym.REALISTIC_SENSING)")
    sensing.add_argument("--obs-delay", type=float, metavar="MS", help="Age of each observation (ms)")
    sensing.add_argument("--action-delay", type=float, metavar="MS", help="Delay from an action to the servos (ms)")
    sensing.add_argument("--pos-noise", type=float, metavar="MM", help="Ball position noise, std per axis (mm)")
    sensing.add_argument("--angle-noise", type=float, metavar="DEG", help="Plate angle noise, std (degrees)")
    sensing.add_argument("--dropout", type=float, metavar="P",
                         help="Probability that a frame misses the ball (0-1); 5 misses in a row end the episode")
    return sensing


def sensor_kwargs_from_args(args, parser) -> dict:
    """
    The CyberrunnerSimGym keyword arguments (SI units) for the options of add_sensor_args: the REALISTIC_SENSING
    preset with --realistic, with each given option replacing its part. Invalid values end the program via parser.
    """
    sensor = dict(CyberrunnerSimGym.REALISTIC_SENSING) if args.realistic else {}
    for name, flag, value, to_si in [("obs_delay", "--obs-delay", args.obs_delay, 1e-3),
                                     ("action_delay", "--action-delay", args.action_delay, 1e-3),
                                     ("pos_noise", "--pos-noise", args.pos_noise, 1e-3),
                                     ("angle_noise", "--angle-noise", args.angle_noise, np.pi / 180),
                                     ("dropout_prob", "--dropout", args.dropout, 1.0)]:
        if value is not None:
            if value < 0 or (name == "dropout_prob" and value > 1):
                parser.error(f"{flag} must be {'between 0 and 1' if name == 'dropout_prob' else '>= 0'}, got {value:g}")
            sensor[name] = value * to_si
    return sensor


def describe_sensing(sensor: dict) -> str:
    """A one-line summary of sensor model keyword arguments, in ms, mm and degrees."""
    s = {k: sensor.get(k, 0.0) for k in SENSOR_KEYS}
    ideal = not any(s.values())
    return (f"obs delay {1e3 * s['obs_delay']:g} ms, action delay {1e3 * s['action_delay']:g} ms, "
            f"position noise {1e3 * s['pos_noise']:g} mm, angle noise {np.degrees(s['angle_noise']):g} deg, "
            f"dropout {s['dropout_prob']:g}" + (" (ideal)" if ideal else ""))


class CyberrunnerSimGym(CyberrunnerGym):
    # Sensor model that approximates the real robot (pass as gym.make("cyberrunner-sim-v0", **REALISTIC_SENSING)).
    # Noise: robust standard deviation of the frame-to-frame jitter in the 2026-12-04 manual maze runs
    #   (ball 0.10-0.12 mm, plate angles 0.04-0.05 deg).
    # Delays (2026-12-22): obs_delay is the lag of the received beta estimates behind the servo's encoder. action_delay
    #   is 9 ms from a current command on the serial bus to half that current, plus ~3 ms (estimated) for ROS and the
    #   writes to both servos.
    # Dropouts: 2 single-frame misses in ~3200 frames. CyberrunnerGym rides out gaps shorter than max_missed_frames.
    REALISTIC_SENSING = dict(obs_delay=0.038, action_delay=0.012, pos_noise=0.0001, angle_noise=np.radians(0.05),
                             dropout_prob=6e-4)

    # Simulated time doesn't depend on how fast step() is called, so CyberrunnerGym's 55 Hz warning doesn't apply
    min_step_rate = None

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
        obs_delay: float = 0.0,
        action_delay: float = 0.0,
        pos_noise: float = 0.0,
        angle_noise: float = 0.0,
        dropout_prob: float = 0.0,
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
            obs_delay: Age of the state an observation shows (s): camera exposure, transfer and state estimation
            action_delay: Time from an action to the servos driving the new current (s)
            pos_noise: Standard deviation of the measured ball position, per axis (m)
            angle_noise: Standard deviation of the measured plate angles (rad)
            dropout_prob: Probability that the ball is not detected in an observation (independently per frame). The
                agent then gets the previous observation again; max_missed_frames misses in a row end the episode
            **kwargs: Passed on to CyberrunnerGym (num_rel_path, reward_on_fail, reward_on_goal, ...)
        """
        # These are needed by _init_io, which CyberrunnerGym.__init__ calls at its end
        self.model_path = Path(model_path) if model_path is not None else default_model_path()
        self.control_hz = control_hz
        self.hole_radius = hole_radius
        self.start_noise = start_noise
        self.render_image = render_image
        self.obs_delay = obs_delay
        self.action_delay = action_delay
        self.pos_noise = pos_noise
        self.angle_noise = angle_noise
        self.dropout_prob = dropout_prob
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
        knob_ratio = {self._act_alpha: numeric("knob_ratio_alpha"), self._act_beta: numeric("knob_ratio_beta")}
        self.stall_current = numeric("xl330_stall_current")    # mA
        self.no_load_speed = numeric("xl330_no_load_speed")    # rad/s at the servo shaft
        self.current_limit = numeric("xl330_current_limit")    # mA
        self.sliding_friction_fraction = numeric("sliding_friction_fraction")
        self.stick_slip_speed = numeric("stick_slip_speed")    # rad/s at the servo shaft
        for act, ratio in knob_ratio.items():
            # Plate torque per mA in model units (g*cm^2/s^2; 1 N*m = 1e7): N*m/mA at the servo shaft, times the knob ratio
            torque_per_ma = numeric("xl330_stall_torque") / self.stall_current * 1e7 * ratio
            if not np.isclose(m.actuator_gear[act, 0], torque_per_ma, rtol=0.01):
                raise ValueError(f"Actuator gear {m.actuator_gear[act, 0]:.0f} in {self.model_path.name} does not match "
                                 f"the drive parameters (expected {torque_per_ma:.0f}). Update the motor's gear.")
        # Per actuator: its joint's dof, the knob ratio, and the dry friction at rest
        self._drives = {act: (dof, knob_ratio[act], float(m.dof_frictionloss[dof]))
                        for act, dof in ((self._act_alpha, self._y_rot_dof), (self._act_beta, self._x_rot_dof))}
        self._current_cmd = np.zeros(m.nu)    # Goal Current per actuator (mA), in joint direction

        # Sensor model: past joint positions for delayed observations (one per physics step), and actions in flight
        self._obs_delay_steps = max(0, round(self.obs_delay / m.opt.timestep))
        self._action_delay_steps = max(0, round(self.action_delay / m.opt.timestep))
        self._qpos_history = collections.deque(maxlen=self._obs_delay_steps + 1)
        self._pending_cmds = collections.deque()   # (physics step at which it takes effect, currents)
        self._physics_step = 0
        self._meas_data = mujoco.MjData(m)         # The (delayed) state an observation is made of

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
        self._pending_cmds.clear()
        self._physics_step = 0
        self._qpos_history.clear()
        self._qpos_history.append(self.data.qpos.copy())   # Before the reset, the board was at rest in this state

    def _send_action(self, action):
        """Convert a relative action in [-1, 1]^2 to Goal Current commands (mA), as CyberrunnerGym does for the servos."""
        i = self._action_to_currents(action)
        cmd = np.zeros_like(self._current_cmd)
        cmd[self._act_alpha] = -i[0]   # alpha = -y_rot
        cmd[self._act_beta] = i[1]
        if self._action_delay_steps == 0:
            self._current_cmd = cmd
        else:
            self._pending_cmds.append((self._physics_step + self._action_delay_steps, cmd))

    def _apply_drive_model(self):
        """
        Set the actuator currents and the dry friction for the present speed of the servos.

        In current control mode the servo drives the commanded current until the back-EMF leaves too little of the
        5 V supply. The DC motor line through the datasheet's stall and no-load points gives the reachable range:
        stall_current * (-1 - w / w0) <= i <= stall_current * (1 - w / w0), w being the servo shaft speed.

        The dry friction is highest at rest and falls to a small fraction as the servo starts to turn, so the plate
        sticks and then jumps, as on the robot. The friction that grows with speed is the joint damping in the model.
        """
        m, d = self.model, self.data
        for act, (dof, ratio, friction) in self._drives.items():
            speed = d.qvel[dof] * ratio    # rad/s at the servo shaft
            sliding = self.sliding_friction_fraction
            m.dof_frictionloss[dof] = friction * (sliding + (1.0 - sliding) * np.exp(-abs(speed) / self.stick_slip_speed))

            w = speed / self.no_load_speed
            hi = min(self.current_limit, self.stall_current * (1.0 - w))
            lo = max(-self.current_limit, self.stall_current * (-1.0 - w))
            d.ctrl[act] = min(max(self._current_cmd[act], lo), hi)

    def _get_obs(self):
        """Advance the simulation by one control period and return the (not yet normalized) observation."""
        m, d = self.model, self.data
        for _ in range(self.n_substeps):
            while self._pending_cmds and self._pending_cmds[0][0] <= self._physics_step:
                self._current_cmd = self._pending_cmds.popleft()[1]
            self._apply_drive_model()
            mujoco.mj_step(m, d)
            self._physics_step += 1
            if self._obs_delay_steps:
                self._qpos_history.append(d.qpos.copy())
        mujoco.mj_forward(m, d)   # Bring positions up to date with the last integration step

        # The state the camera saw obs_delay ago
        if self._obs_delay_steps:
            seen = self._meas_data
            seen.qpos[:] = self._qpos_history[0]
            mujoco.mj_kinematics(m, seen)
        else:
            seen = d
        ball_xy = self._ball_in_board_frame(seen)[:2] / self.CM_PER_M
        angles = np.array([-seen.qpos[self._y_rot_qpos], seen.qpos[self._x_rot_qpos]])

        # The real environment reports the ball as missing once it drops into a hole
        self.in_hole = bool(len(self.holes)) and \
            bool(np.min(np.linalg.norm(self.holes - ball_xy, axis=1)) < self.hole_radius)
        dropout = self.steps > 0 and self.dropout_prob > 0 and self.np_random.random() < self.dropout_prob
        self.ball_detected = not (self.in_hole or dropout)

        if self.ball_detected:
            # What the state estimator reports
            if self.pos_noise:
                ball_xy = ball_xy + self.np_random.normal(0.0, self.pos_noise, size=2)
            if self.angle_noise:
                angles = angles + self.np_random.normal(0.0, self.angle_noise, size=2)
            states = np.array([angles[0], angles[1], ball_xy[0], ball_xy[1]])
            rel_path = self.p.get_rel_path(states[2:], self.num_rel_path, 60).flatten()
            self.obs = {"states": states, "goal": rel_path, "image": self._ball_subimage(ball_xy, seen)}
        # Like CyberrunnerGym, keep the last observation when the ball isn't detected (the episode ends anyway)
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
        self.missed_frames = 0

        self._reset_board()
        obs = self._get_obs()
        self.prev_path_pos = self.p.closest_point(obs["states"][2:4])[0]

        self._normalize_obs(obs)
        obs["progress"] = np.asarray([1 + self.prev_path_pos], dtype=np.float32)
        obs["log_reward"] = np.array([0], dtype=np.float32)

        # Used by CyberrunnerGym.step to measure the step rate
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
        """True tilt of the long (x) axis now, in rad, about -Y."""
        return float(-self.data.qpos[self._y_rot_qpos])

    @property
    def beta(self) -> float:
        """True tilt of the short (y) axis now, in rad, about +X."""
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

    def _ball_in_board_frame(self, d=None) -> np.ndarray:
        """Ball centre in the board body frame (cm). Origin: lower-left corner of the playing surface."""
        d = self.data if d is None else d
        R = d.xmat[self._board_id].reshape(3, 3)
        return R.T @ (d.xpos[self._ball_id] - d.xpos[self._board_id])

    def ball_position(self) -> np.ndarray:
        """True ball (x, y) now, in metres, in the layout frame used by the path and the observations."""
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

    def _ball_subimage(self, ball_xy, d=None) -> np.ndarray:
        """
        A 64x64 grayscale top view of the board around ball_xy (1 px/mm, +x right, +y up), like the estimator's,
        which crops it around the detected ball position. d: the state to render (default: the current one).
        """
        if self._img_renderer is None:
            return np.zeros((self.SUBIMG_SIZE, self.SUBIMG_SIZE, 1), dtype=np.uint8)

        m, d = self.model, (self.data if d is None else d)
        m.cam_pos[self._cam_id] = [ball_xy[0] * self.CM_PER_M, ball_xy[1] * self.CM_PER_M, self.SUBIMG_CAM_HEIGHT]
        mujoco.mj_camlight(m, d)   # Recompute the camera pose from the updated cam_pos

        self._img_renderer.update_scene(d, camera=self._cam_id)
        self._img_renderer.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = False   # 3x faster, and the real view is lit from above
        rgb = self._img_renderer.render()
        return rgb.mean(axis=-1, keepdims=True).astype(np.uint8)

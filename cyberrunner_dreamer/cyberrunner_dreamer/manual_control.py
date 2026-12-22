"""
Drive the ball through the labyrinth by hand, with the keyboard, on the robot or in the MuJoCo simulation.

    source /opt/ros/jazzy/setup.bash && source ~/cyberrunner_ws/install/setup.bash
    ros2 run cyberrunner_dreamer manual --sim                  # in the simulation
    ros2 launch cyberrunner_dreamer manual_launch.xml          # on the robot: camera, estimator, servos and this program

Keys (the window must have the focus):
    arrows / WASD   Roll the ball that way. Without a key it brakes and stays where it is
    + / -           Faster / slower
    P               Solve the maze by itself, from where the ball is / stop. Any arrow key takes over
    T               Turn the assist off / on. Without it the keys set the tilt of the board, not the ball's speed
    R               Simulation only: put the ball back at the start
    Esc / Q         Quit

Input devices are classes with a read() method, see KeyboardInput; a joystick can be added as another.
"""
import argparse
import collections
import os
import time

import numpy as np
import pygame
import rclpy
from ament_index_python.packages import get_package_share_directory
from cyberrunner_interfaces.msg import DynamixelVel, StateEstimateSub

from cyberrunner_dreamer import cyberrunner_layout
from cyberrunner_dreamer.env import CyberrunnerGym
from cyberrunner_dreamer.path import LinearPath

PATH_FILE = os.path.join(get_package_share_directory("cyberrunner_dreamer"), "path_0002_hard.pkl")
SLOPES_FILE = os.path.join(get_package_share_directory("cyberrunner_dreamer"), "board_slopes.npz")

# Turns a direction as the player sees it into the camera image's (x right, y up), for each side of the image to sit at
SIDES = {
    "bottom": np.array([[1, 0], [0, 1]]),
    "right": np.array([[0, -1], [1, 0]]),
    "top": np.array([[-1, 0], [0, -1]]),
    "left": np.array([[0, 1], [-1, 0]]),
}


class KeyboardInput:
    """Direction from the arrow keys or WASD."""

    KEYS = {
        (1, 0): (pygame.K_RIGHT, pygame.K_d),
        (-1, 0): (pygame.K_LEFT, pygame.K_a),
        (0, 1): (pygame.K_UP, pygame.K_w),
        (0, -1): (pygame.K_DOWN, pygame.K_s),
    }

    def read(self) -> np.ndarray:
        """The wanted direction (x: right, y: up/away), each from -1 to 1. (0, 0) means level."""
        if not pygame.key.get_focused():
            return np.zeros(2)
        pressed = pygame.key.get_pressed()
        return np.sum([d for d, keys in self.KEYS.items() if any(pressed[k] for k in keys)] or [(0, 0)], axis=0).astype(float)


class TiltController:
    """
    Drives the plate to target angles: from (alpha, beta) in rad to plate speeds in rad/s.

    The servos follow the speeds closely, using their own encoders. So the plate's angle is the sum of the speeds so far
    plus an offset, and the late and noisy camera angles are only needed to correct the offset, slowly.

    The plate hangs on elastic cords and swings when it is moved quickly. So each movement is split into two parts, half a
    swing apart, whose swings cancel each other (a "zero vibration" input shaper).
    """

    # The swinging of the plate (alpha, beta), measured on the robot on 2026-12-22
    SWING_FREQUENCY = np.array([5.1, 6.6])    # Hz
    SWING_DAMPING = np.array([0.17, 0.21])    # Damping ratio
    SHAPE = True

    def __init__(self, gain=20.0, max_speed=np.radians(25.0), offset_gain=1.5, delay=0.055, tolerance=np.radians(0.05)):
        self.gain = gain                  # 1/s
        self.max_speed = max_speed        # rad/s
        self.offset_gain = offset_gain    # 1/s
        self.delay = delay                # s, from a speed command to the camera angles that show it
        self.tolerance = tolerance        # rad
        self.reset()

    def reset(self):
        self.moved = np.zeros(2)          # Sum of the speeds so far
        self.asked = np.zeros(2)          # The same before the movements are split
        self.asked_history = collections.deque([(0.0, np.zeros(2))])    # (time, asked)
        self.offset = None
        self.history = collections.deque()    # (age in s when the newest was added, moved)
        self.time = 0.0

    @property
    def angles(self):
        """The present plate angles, without the camera's delay."""
        return self.moved + self.offset

    def __call__(self, target, measured, dt):
        """measured: the camera's angles, or None for a missed frame."""
        self.time += dt
        self.history.append((self.time, self.moved.copy()))
        while len(self.history) > 1 and self.history[1][0] <= self.time - self.delay:
            self.history.popleft()
        if measured is not None:
            offset = measured - self.history[0][1]
            if self.offset is None:
                self.offset = offset
            self.offset += min(self.offset_gain * dt, 1.0) * (offset - self.offset)

        error = target - (self.asked + self.offset)
        speed = np.where(np.abs(error) > self.tolerance, self.gain * error, 0.0)
        speed = np.clip(speed, -self.max_speed, self.max_speed)
        self.asked = self.asked + speed * dt
        moved = self._split(self.time + dt) if self.SHAPE else self.asked
        speed, self.moved = (moved - self.moved) / dt, moved
        return speed

    def _split(self, time):
        """The movement at this time, with a part of it delayed by half a swing."""
        self.asked_history.append((time, self.asked.copy()))
        root = np.sqrt(1.0 - self.SWING_DAMPING ** 2)
        delay = 0.5 / (self.SWING_FREQUENCY * root)
        while len(self.asked_history) > 2 and self.asked_history[1][0] < time - delay.max():
            self.asked_history.popleft()
        times, asked = (np.array(q) for q in zip(*self.asked_history))
        late = np.array([np.interp(time - delay[i], times, asked[:, i]) for i in range(2)])
        share = 1.0 / (1.0 + np.exp(-self.SWING_DAMPING * np.pi / root))    # Of the first part
        return share * self.asked + (1.0 - share) * late


class SlopeMap:
    """The local slopes of the uneven board: how much it pulls the ball toward (+x, +y), in rad of tilt."""

    def __init__(self, x, y, slope):
        """x, y: grid in mm. slope: (len(x), len(y), 2) in degrees."""
        self.first, self.step = np.array([x[0], y[0]]), np.array([x[1] - x[0], y[1] - y[0]])
        self.slope = np.radians(slope)

    def __call__(self, position):
        i, j = np.clip(np.rint((position * 1e3 - self.first) / self.step).astype(int), 0,
                       np.array(self.slope.shape[:2]) - 1)
        return self.slope[i, j]


class BallAssist:
    """
    Makes the ball roll at the speed the player asks for, and brakes and holds it when they let go.

    A reference point moves at the wanted speed, and the tilt pulls the ball to it like a damped spring. The reference
    can't get far ahead of the ball, so the board only tilts a little when the ball is blocked by a wall.
    """

    ACCELERATION = 5.0 / 7.0 * 9.81    # m/s^2 per rad of tilt, for a rolling ball
    MAX_TILT = np.radians([7.0, 5.0])    # alpha, beta; the board's stops are at about 9 and 6 deg
    ROLLING = 0.5 * np.radians(1.0) * ACCELERATION    # m/s^2, rolling friction: 0.5-0.6 deg of tilt on the robot
    # A ball at rest needs a tilt of 1-2 deg to start, and more than 5 deg in some places. While it is stuck, the board
    # gives it kicks, each stronger than the one before, and tilts back a little in between
    KICK_TIME, KICK_PERIOD = 0.14, 0.35               # s
    FIRST_KICK = np.radians(1.2) * ACCELERATION       # m/s^2
    KICK_INCREASE = np.radians(0.7) * ACCELERATION    # m/s^2
    MAX_KICK = np.radians(8.0) * ACCELERATION         # m/s^2
    TILT_BACK = np.radians(1.0) * ACCELERATION        # m/s^2
    MAX_INTEGRAL = 0.12                               # m/s^2, ~1 deg
    MOVING_TIME = 0.3                                 # s of motion after which the next kicks start weak again
    STUCK_TIME, STUCK_DISTANCE = 0.15, 0.0007         # It is stuck if it moved less than this (m) in this time (s)
    MAX_MISSED = 0.15                  # s without a ball position before the board goes to level

    def __init__(self, stiffness=20.0, damping=8.0, integral=10.0, max_lead=0.008, acceleration=0.3, smoothing=0.08,
                 delay=0.045, tilt_lag=0.06, correction=(0.35, 6.0), tolerance=0.003):
        self.stiffness = stiffness     # 1/s^2
        self.damping = damping         # 1/s
        self.integral_gain = integral  # 1/s^3
        self.max_lead = max_lead       # m
        self.acceleration = acceleration    # m/s^2, how fast the reference changes its speed
        self.smoothing = smoothing     # s, over which the reference's acceleration builds up
        self.delay = delay             # s, age of the ball positions
        self.tilt_lag = tilt_lag       # s, by which the board follows the target tilt
        self.correction = correction   # How much the measurements correct the estimated position (-) and velocity (1/s)
        self.tolerance = tolerance     # m from the reference within which a ball at rest may stay
        self.slopes = None             # Optional SlopeMap: where the board is uneven
        self.reset()

    def reset(self):
        self.position = None
        self.velocity = np.zeros(2)
        self.reference = np.zeros(2)
        self.reference_velocity = np.zeros(2)
        self.reference_acceleration = np.zeros(2)
        self.tilts = collections.deque()    # (tilt, dt) since the camera image that we have
        self.integral = np.zeros(2)
        self.missed = 0.0
        self.jumps = 0
        self.kicking = 0.0                 # s, for how long there have been kicks
        self.moving = 0.0                  # s, for how long the ball has been moving
        self.seen = collections.deque()    # (ball, dt) during the last STUCK_TIME
        self.stuck = False

    def __call__(self, wanted_velocity, ball, angles, dt):
        """
        wanted_velocity: m/s in the image's (x, y). ball: measured (x, y) in m, or None. angles: present tilt, rad.
        Returns the target (alpha, beta) in rad.
        """
        # Ignore a jump that lasts for only one or two frames: a corrupted camera image. Otherwise, it is a new ball
        if ball is not None and self.position is not None and np.linalg.norm(ball - self.position) > 0.03:
            self.jumps += 1
            if self.jumps < 3:
                ball = None
        elif ball is not None:
            self.jumps = 0

        if ball is None:
            self.missed += dt
            if self.position is None or self.missed > self.MAX_MISSED:
                self.reset()
                return np.zeros(2)
        else:
            self.missed = 0.0
            if self.position is None or self.jumps:    # A new ball
                self.reset()
                self.position, self.reference = ball.copy(), ball.copy()

        # Estimate the ball's motion at the time of the camera image: predict it from the tilt, then correct it with
        # the measurement
        self.tilts.append((np.array(angles), dt))
        while sum(t for _, t in self.tilts) - self.tilts[0][1] >= self.delay:
            tilt, step = self.tilts.popleft()
            self.velocity = self._predict(self.velocity, tilt, step)
            self.position = self.position + self.velocity * step
        if ball is not None:
            error = ball - self.position
            self.position = self.position + self.correction[0] * error
            self.velocity = self.velocity + self.correction[1] * error
            self.seen.append((ball, dt))
            while sum(t for _, t in self.seen) - self.seen[0][1] > self.STUCK_TIME:
                self.seen.popleft()
            self.stuck = (sum(t for _, t in self.seen) > 0.8 * self.STUCK_TIME
                          and np.linalg.norm(ball - self.seen[0][0]) < self.STUCK_DISTANCE)
            if self.stuck:
                self.velocity = np.zeros(2)
        # ...and from there, the motion when the board will have reacted
        now, velocity = self.position, self.velocity
        for tilt, step in [*self.tilts, (np.array(angles), self.tilt_lag)]:
            velocity = self._predict(velocity, tilt, step)
            now = now + velocity * step

        self._move_reference(wanted_velocity, now, dt)

        lead = self.reference - now
        distance = np.linalg.norm(lead)
        push = 0.0
        if self.stuck and distance > self.tolerance:
            kick, phase = divmod(self.kicking, self.KICK_PERIOD)
            push = min(self.FIRST_KICK + kick * self.KICK_INCREASE, self.MAX_KICK)
            if phase > self.KICK_TIME:
                push = -self.TILT_BACK
            self.kicking += dt
            self.moving = 0.0
        elif not self.stuck:
            self.moving += dt
            if self.moving > self.MOVING_TIME:
                self.kicking = 0.0
            self.integral = np.clip(self.integral + self.integral_gain * lead * dt,
                                    -self.MAX_INTEGRAL, self.MAX_INTEGRAL)
        friction = self.ROLLING * self.reference_velocity / max(np.linalg.norm(self.reference_velocity), 0.005)
        acceleration = (self.stiffness * lead + self.damping * (self.reference_velocity - velocity)
                        + self.reference_acceleration + self.integral + friction - self._slope(now)
                        + push * lead / max(distance, 1e-9))
        return np.clip(-acceleration / self.ACCELERATION, -self.MAX_TILT, self.MAX_TILT)

    def _slope(self, position):
        """The acceleration (m/s^2) of the ball by the unevenness of the board."""
        return np.zeros(2) if self.slopes is None else self.ACCELERATION * self.slopes(position)

    def _predict(self, velocity, tilt, dt):
        """The ball's velocity after dt at this tilt."""
        if self.stuck:
            return np.zeros(2)
        velocity = velocity + (self._slope(self.position) - self.ACCELERATION * tilt) * dt
        return velocity * max(0.0, 1.0 - self.ROLLING * dt / max(np.linalg.norm(velocity), 1e-6))

    def _move_reference(self, wanted_velocity, now, dt):
        """Move the reference smoothly toward the wanted velocity. now: the predicted ball position."""
        wanted = np.clip((wanted_velocity - self.reference_velocity) / self.smoothing, -self.acceleration, self.acceleration)
        self.reference_acceleration = (self.reference_acceleration
                                       + (wanted - self.reference_acceleration) * min(dt / (self.smoothing / 2), 1.0))
        self.reference_velocity = self.reference_velocity + self.reference_acceleration * dt
        self.reference = np.clip(self.reference + self.reference_velocity * dt, now - self.max_lead, now + self.max_lead)


class PathFollower(BallAssist):
    """
    Solves the maze: PD control (with a small integral part) of the ball's position along the path to the goal.

    The reference point moves along the smoothed path, slower in bends, and waits when the ball falls behind.
    """

    SMOOTHING = 0.004         # m, over which the corners of the path are rounded
    MAX_ERROR = 0.006         # m from the reference at which it waits for the ball
    LOST_ERROR = 0.015        # m from the reference at which to look for the closest point of the path again
    MAX_JUMP = 0.06           # m along the path, by which it may skip ahead or back without stopping
    SETTLE_TIME = 1.0         # s for which a new ball must lie still before it starts

    def __init__(self, path, speed=0.02, bend_acceleration=0.06, max_shift=0.003,
                 layout=cyberrunner_layout.cyberrunner_hard_layout, stiffness=20.0, integral=20.0, **gains):
        self.speed = speed    # m/s
        self.path = path
        self.ds = path.distance
        self.points = self._make_room(np.asarray(path.points, dtype=float), layout, max_shift)
        self.tangent = np.gradient(self.points, self.ds, axis=0)
        self.curvature = np.gradient(self.tangent, self.ds, axis=0)
        # The speed limit in bends, and before and after them, as squared speeds
        limit = bend_acceleration / np.maximum(np.linalg.norm(self.curvature, axis=1), 1e-6)
        limit[-1] = 0.0
        for order in (range(len(limit) - 2, -1, -1), range(1, len(limit))):
            step = 1 if order.step == -1 else -1
            for i in order:
                if step == 1 or i < len(limit) - 1:
                    limit[i] = min(limit[i], max(limit[i + step], 1e-5) + 2 * bend_acceleration * self.ds)
        self.speed_limit = np.sqrt(limit)
        super().__init__(stiffness=stiffness, integral=integral, **gains)

    def _make_room(self, points, layout, max_shift):
        """
        Round the corners of the path and shift it, by up to max_shift (m), away from holes, as far as the walls allow.
        """
        n = int(4 * self.SMOOTHING / self.ds)
        kernel = np.exp(-0.5 * (np.arange(-n, n + 1) * self.ds / self.SMOOTHING) ** 2)

        def smooth(p):
            padded = np.pad(p, ((n, n), (0, 0)), mode="edge")
            return np.stack([np.convolve(q, kernel / kernel.sum(), mode="valid") for q in padded.T], axis=1)

        holes = np.asarray(layout["holes"], dtype=float)[:, :2]
        starts = np.array([(x0, y) for x0, _, y in layout["walls_h"]] + [(x, y0) for y0, _, x in layout["walls_v"]])
        ends = np.array([(x1, y) for _, x1, y in layout["walls_h"]] + [(x, y1) for _, y1, x in layout["walls_v"]])
        along = ends - starts
        rounded = smooth(points)
        shift = np.zeros_like(rounded)
        for _ in range(30 if max_shift > 0 else 0):
            position = (rounded + shift)[:, None]
            t = np.clip(np.sum((position - starts) * along, axis=2) / np.sum(along ** 2, axis=1), 0.0, 1.0)
            push = 0.0
            for away, wanted in ((position - holes, 0.016), (position - starts - t[..., None] * along, 0.0095)):
                distance = np.linalg.norm(away, axis=2, keepdims=True)
                push = push + np.sum(away / distance * np.maximum(wanted - distance, 0.0), axis=1)
            shift = smooth(shift + 0.3 * push)
            shift *= np.minimum(1.0, max_shift / np.maximum(np.linalg.norm(shift, axis=1, keepdims=True), 1e-9))
        return rounded + shift

    def reset(self):
        learned = getattr(self, "integral", np.zeros(2))
        super().reset()
        self.integral = learned    # The same board, so it still applies to the next ball
        self.index = None      # Position of the reference on the path, in points
        self.still = 0.0
        self.error = 0.0

    @property
    def progress(self):
        """Share of the path done, or None before the start."""
        return None if self.index is None else self.index / (len(self.points) - 1)

    def _move_reference(self, wanted_velocity, now, dt):
        self.reference_velocity = np.zeros(2)
        self.reference_acceleration = np.zeros(2)
        if self.index is None:
            # Hold the new ball where it is, until it lies still. Meanwhile the integral part learns how far the measured
            # angles are from level
            super()._move_reference(np.zeros(2), now, dt)
            self.still = self.still + dt if np.linalg.norm(self.velocity) < 0.015 else 0.0
            if self.still > self.SETTLE_TIME:
                self._find(now)
            return

        self.error = np.linalg.norm(self.points[int(self.index)] - now)
        if self.error > self.LOST_ERROR:
            self._find(now)
            if self.index is None:
                self.reference = now.copy()
                return
        i = int(self.index)
        speed = min(self.speed, self.speed_limit[i]) * np.clip(1.5 - 1.5 * self.error / self.MAX_ERROR, 0.0, 1.0)
        self.index = min(self.index + speed * dt / self.ds, len(self.points) - 1.0)
        i = int(self.index)
        lead = self.points[i] - now
        distance = np.linalg.norm(lead)
        self.reference = now + lead * min(1.0, 1.5 * self.max_lead / max(distance, 1e-9))
        self.reference_velocity = self.tangent[i] * speed
        self.reference_acceleration = self.curvature[i] * speed ** 2

    def _find(self, position):
        """Continue from the closest point of the path that is not behind a wall."""
        index = self.path.closest_point(position)[0]
        if index < 0:
            return
        if self.index is None or abs(index - self.index) * self.ds < self.MAX_JUMP:
            self.index = float(index)
        else:
            self.index, self.still = None, 0.0    # Somewhere else: hold the ball until it lies still, then continue there


class RobotBoard:
    """The real labyrinth, through the state estimation and Dynamixel nodes."""

    name = "robot"
    waiting = "Waiting for the board angles (is the estimator running, are all markers visible?)"
    KNOB_RATIO = np.array([10.4, 12.7])    # Servo rotation per plate rotation, alpha and beta
    CENTER = np.array([0.276, 0.231]) / 2.0    # m. The estimator measures from here, the path from the lower-left corner

    def __init__(self):
        rclpy.init()
        self.node = rclpy.create_node("cyberrunner_manual")
        self.publisher = self.node.create_publisher(DynamixelVel, "cyberrunner_dynamixel/servo_velocity", 1)
        self.node.create_subscription(
            StateEstimateSub, "cyberrunner_state_estimation/estimate_subimg", self._on_estimate, 1)
        self.state = None
        # Measured on our board on 2026-12-22. Another board has other slopes: remove the file or measure it again
        self.slopes = SlopeMap(**np.load(SLOPES_FILE)) if os.path.exists(SLOPES_FILE) else None

    def _on_estimate(self, msg):
        ball = np.array([msg.state.x_b, msg.state.y_b]) + self.CENTER
        self.state = np.array([msg.state.alpha, msg.state.beta, *ball])

    def step(self, speed):
        """
        Send the plate speeds (alpha, beta; rad/s) and wait for the next camera frame.
        Returns its plate angles (rad) and ball position (m), each None if unknown.
        """
        servo = np.degrees(speed) * self.KNOB_RATIO * (CyberrunnerGym.alpha_fac, CyberrunnerGym.beta_fac)
        self.publisher.publish(DynamixelVel(vel_1=float(servo[0]), vel_2=float(servo[1])))

        self.state = None
        end = time.monotonic() + 0.05
        while self.state is None and time.monotonic() < end and rclpy.ok():
            rclpy.spin_once(self.node, timeout_sec=0.01)
        if self.state is None:
            return None, None
        return tuple(v if np.all(np.isfinite(v)) else None for v in (self.state[:2], self.state[2:]))

    def picture(self):
        return None

    def new_ball(self):
        pass

    def close(self):
        self.node.destroy_node()
        rclpy.try_shutdown()


class SimBoard:
    """The MuJoCo simulation, in real time, with the delays and noise of the real robot."""

    name = "simulation"
    slopes = None    # The simulated board is flat
    waiting = "Starting..."

    def __init__(self, realistic=True, show=True, seed=None, **kwargs):
        import mujoco
        from cyberrunner_dreamer.sim_env import CyberrunnerSimGym

        class Env(CyberrunnerSimGym):
            """With the Dynamixel node's servo velocity mode instead of current commands (see velocity_loop there)."""

            LOOP_PERIOD = 0.006    # s

            # Rolling friction of the ball, as the tilt (deg) that just keeps it rolling and that makes it start. From
            # the recordings of the robot (2026-12-04 and 2026-12-22): 0.5-0.6 deg, and 1-2 deg, depending on the place
            rolling_tilt = 0.55 if realistic else 0.0
            starting_tilt = 1.6 if realistic else 0.0
            swinging = realistic    # The plate swings on its elastic cords (see TiltController)

            def _reset_board(self):
                super()._reset_board()
                self.speed = np.zeros(2)       # Servo speeds (alpha, beta), deg/s; positive raises the angle
                self.swing = np.zeros((2, 2))  # The speed with the swinging, and its rate
                self.goal = None
                self.speeds = collections.deque(maxlen=5)
                self.integral = np.zeros(2)
                self.next_loop = 0.0

            def _apply_drive_model(self):
                if self.data.time >= self.next_loop:
                    self.next_loop = self.data.time + self.LOOP_PERIOD
                    position = np.degrees([self.alpha, self.beta]) * RobotBoard.KNOB_RATIO
                    speed = np.degrees([self.alpha_rate, self.beta_rate]) * RobotBoard.KNOB_RATIO
                    self.goal = position if self.goal is None else self.goal
                    # The simulated plate is stiff, so it gets the swinging through the wanted speed
                    wanted = self.speed
                    if self.swinging:
                        w = 2 * np.pi * TiltController.SWING_FREQUENCY
                        self.swing[1] += self.LOOP_PERIOD * (
                            w ** 2 * (self.speed - self.swing[0]) - 2 * TiltController.SWING_DAMPING * w * self.swing[1])
                        self.swing[0] += self.LOOP_PERIOD * self.swing[1]
                        wanted = self.swing[0].copy()
                    self.goal = np.clip(self.goal + wanted * self.LOOP_PERIOD, position - 8.0, position + 8.0)
                    error = self.goal - position
                    rest = (np.abs(wanted) < 1.0) & (np.abs(error) < 1.5)
                    self.integral = np.where(
                        rest, 0.0, np.clip(self.integral + 15.0 * error * self.LOOP_PERIOD, -20.0, 20.0))
                    # The servo reports its speed late
                    self.speeds.append(speed)
                    current = np.where(rest, 0.0, 2.0 * error + 20.0 * np.clip(error / 2.5, -1.0, 1.0) + self.integral
                                       + 0.19 * wanted - 0.1 * (self.speeds[0] - wanted))
                    self._send_action(np.clip(current, -65.0, 65.0) / self.max_current)
                super()._apply_drive_model()
                self._apply_ball_friction()

            def _apply_ball_friction(self):
                d = self.data
                up = d.xmat[self._board_id].reshape(3, 3)[:, 2]
                velocity = d.qvel[self._ball_qvel:self._ball_qvel + 3].copy()    # cm/s
                velocity -= velocity @ up * up
                speed = np.linalg.norm(velocity)
                x, y = d.qpos[self._ball_qpos:self._ball_qpos + 2]
                starting = self.starting_tilt * (1.0 + 0.3 * np.sin(3.1 * x) * np.sin(2.7 * y))
                tilt = self.rolling_tilt + max(starting - self.rolling_tilt, 0.0) * np.exp(-speed / 0.4)
                force = self.model.body_mass[self._ball_id] * 981.0 * np.radians(tilt)
                d.xfrc_applied[self._ball_id, :3] = -force * velocity / max(speed, 0.1)

        sensing = dict(CyberrunnerSimGym.REALISTIC_SENSING, action_delay=0.004) if realistic else {}
        self.env = Env(render_image=False, **{**sensing, **kwargs})
        self.env.reset(seed=seed)
        self.renderer = mujoco.Renderer(self.env.model, 480, 640) if show else None
        self.next_tick = time.monotonic()
        self.lost_since = None

    def step(self, speed):
        env = self.env
        env.speed = np.degrees(speed) * RobotBoard.KNOB_RATIO
        env._get_obs()

        # Put the ball back a second after it fell into a hole
        if env.in_hole and self.lost_since is None:
            self.lost_since = env.data.time
        if self.lost_since is not None and env.data.time - self.lost_since > 1.0:
            self.new_ball()

        if self.renderer is not None:    # Real time
            self.next_tick = max(self.next_tick + env.dt, time.monotonic() - 0.1)
            time.sleep(max(0.0, self.next_tick - time.monotonic()))
        # The angles are known without the ball, too, but env.obs is only updated with it
        if not env.ball_detected:
            return np.array([env.alpha, env.beta]), None
        return env.obs["states"][:2].copy(), env.obs["states"][2:4].copy()

    def picture(self):
        self.renderer.update_scene(self.env.data, camera="fov_camera")
        return self.renderer.render()

    def new_ball(self):
        self.env.reset()
        self.lost_since = None

    def close(self):
        if self.renderer is not None:
            self.renderer.close()
        self.env.close()


class ManualControl:
    """Combines the input, the assist, the tilt controller and a board, one camera frame at a time."""

    TILT_SPEED = np.radians(12.0)    # rad/s at which the target tilt follows the keys without the assist
    MAX_ANGLE_AGE = 0.1              # s; without newer angles, the board goes to level by the servos' encoders...
    MAX_BLIND_TIME = 1.0             # s; ...and then stops moving

    def __init__(self, board, device, side="bottom", max_tilt=1.5, ball_speed=0.02, assist=True, auto_speed=0.02, log=None):
        self.board, self.device = board, device
        self.side = SIDES[side]
        self.max_tilt = max_tilt         # degrees, without the assist
        self.ball_speed = ball_speed     # m/s, with the assist
        self.assist = assist
        self.controller = TiltController()
        self.ball_assist = BallAssist()
        self.follower = PathFollower(LinearPath.load(PATH_FILE), auto_speed)
        self.ball_assist.slopes = self.follower.slopes = board.slopes
        self.auto = False
        self.log = log                   # An open file for a CSV log, or None
        self.start = time.monotonic()
        if log is not None:
            log.write("t,dt,auto,index,alpha,beta,x,y,target_alpha,target_beta,plate_alpha,plate_beta,"
                      "speed_alpha,speed_beta,ref_x,ref_y,vel_x,vel_y,int_x,int_y\n")
        self.target = np.zeros(2)        # (alpha, beta), rad
        self.angles = self.ball = None   # The latest known angles (rad) and ball position (m)
        self.time = time.monotonic()
        self.angles_age = 0.0            # s
        self.speed = np.zeros(2)         # Plate speeds, rad/s

    @property
    def ready(self):
        return self.angles is not None

    def faster(self, direction):
        """Increase (1) or decrease (-1) the ball speed or, without the assist, the maximum tilt."""
        if self.auto:
            self.follower.speed = float(np.clip(self.follower.speed + 0.005 * direction, 0.01, 0.12))
        elif self.assist:
            self.ball_speed = float(np.clip(self.ball_speed + 0.01 * direction, 0.01, 0.12))
        else:
            self.max_tilt = float(np.clip(self.max_tilt + 0.5 * direction, 0.5, 5.0))

    def toggle_auto(self):
        """Start or stop solving the maze. Afterwards the assist holds the ball."""
        self.auto = not self.auto
        self.follower.reset()
        self.ball_assist.reset()

    def toggle_assist(self):
        self.assist = not self.assist
        self.ball_assist.reset()

    def step(self, dt=None):
        """One control step. dt: the time step (s), by default measured."""
        angles, self.ball = self.board.step(self.speed)
        now = time.monotonic()
        dt = float(np.clip(now - self.time, 0.001, 0.1)) if dt is None else dt
        self.time = now

        if angles is not None:
            self.angles, self.angles_age = np.array(angles), 0.0
        else:
            self.angles_age += dt
            if self.angles_age > self.MAX_ANGLE_AGE:
                self.angles = None
        if self.angles is None:
            self.target = np.zeros(2)
            self.ball_assist.reset()
            self.follower.reset()
            if self.controller.offset is not None and self.angles_age < self.MAX_BLIND_TIME:
                self.speed = self.controller(self.target, None, dt)
            else:
                self.speed = np.zeros(2)
                self.controller.reset()
            return

        direction = self.side @ self.device.read()    # In the camera image
        if self.auto and np.any(direction):
            self.toggle_auto()    # The player takes over
        tilt = self.controller.angles if self.controller.offset is not None else self.angles
        if self.auto:
            self.target = self.follower(None, self.ball, tilt, dt)
        elif self.assist:
            self.target = self.ball_assist(direction * self.ball_speed, self.ball, tilt, dt)
        else:
            # The ball rolls toward +x when alpha is negative, and toward +y when beta is negative
            wanted = -direction * np.radians(self.max_tilt)
            self.target = self.target + np.clip(wanted - self.target, -self.TILT_SPEED * dt, self.TILT_SPEED * dt)
        self.speed = self.controller(self.target, angles, dt)
        if self.log is not None:
            a = self.follower if self.auto else self.ball_assist
            nan = (np.nan, np.nan)
            row = [now - self.start, dt, self.auto, np.nan if self.follower.index is None else self.follower.index,
                   *(nan if angles is None else angles), *(nan if self.ball is None else self.ball), *self.target,
                   *self.controller.angles, *self.speed, *a.reference, *a.velocity, *a.integral]
            self.log.write(",".join(f"{float(v):.6g}" for v in row) + "\n")

    def stop(self):
        self.speed = np.zeros(2)
        self.board.step(self.speed)


class Window:
    """Shows the simulated board (if any), the tilt and the keys."""

    GAUGE = 160    # px

    def __init__(self, title, picture_size=None):
        self.picture_size = picture_size
        height = self.GAUGE + 20 + (picture_size[1] if picture_size else 0)
        # Without this, SDL shows the window with OpenGL, and MuJoCo's renderer takes over its context: a black window
        os.environ["SDL_FRAMEBUFFER_ACCELERATION"] = "0"
        self.screen = pygame.display.set_mode((640, height))
        pygame.display.set_caption(title)
        self.font = pygame.font.Font(None, 24)

    def draw(self, control, picture):
        self.screen.fill((25, 25, 30))
        top = 10
        if picture is not None:
            self.screen.blit(pygame.surfarray.make_surface(picture.swapaxes(0, 1)), (0, 0))
            top += self.picture_size[1]

        # Tilt gauge: the direction in which the ball rolls, as the player sees it. Ring: wanted, dot: measured
        centre, scale = np.array([90, top + self.GAUGE // 2]), self.GAUGE / 2 / 6.0    # px per degree
        pygame.draw.rect(self.screen, (60, 60, 70), (*(centre - self.GAUGE // 2), self.GAUGE, self.GAUGE))
        pygame.draw.line(self.screen, (110, 110, 120), centre - (self.GAUGE // 2, 0), centre + (self.GAUGE // 2, 0))
        pygame.draw.line(self.screen, (110, 110, 120), centre - (0, self.GAUGE // 2), centre + (0, self.GAUGE // 2))

        def position(angles):
            view = np.clip(-self.screen_side(control) @ np.degrees(angles), -6, 6)
            return (centre + view * scale * (1, -1)).astype(int)
        lines = [control.board.waiting] if not control.ready else []
        if control.ready:
            pygame.draw.circle(self.screen, (255, 200, 60), position(control.target), 9, 2)
            pygame.draw.circle(self.screen, (90, 200, 255), position(control.angles), 5)
            alpha, beta = np.degrees(control.angles)
            lines += [f"Tilt: alpha {alpha:+.1f}, beta {beta:+.1f} deg"]
            if (control.assist or control.auto) and control.ball is None:
                lines += ["No ball seen: the board stays level"]
        if not pygame.key.get_focused():
            lines += ["Click this window to steer"]
        if control.auto:
            done = control.follower.progress
            lines += ["Solving: " + ("waiting for a ball that lies still" if done is None else
                                     "finished!" if done >= 1.0 else f"{100 * done:.0f} % of the path"),
                      f"Speed {100 * control.follower.speed:.1f} cm/s  (+ / -)", "P or arrows: take over    Esc: quit"]
        else:
            lines += ["P: solve the maze"]
            lines += [f"Assist on, ball speed {100 * control.ball_speed:.0f} cm/s  (T, + / -)" if control.assist else
                      f"Assist off, max tilt {control.max_tilt:.1f} deg  (T, + / -)", "Arrows / WASD: steer    Esc: quit"]
        if picture is not None:
            lines += ["R: new ball"]
        for i, text in enumerate(lines):
            self.screen.blit(self.font.render(text, True, (230, 230, 230)), (190, top + 8 + 28 * i))
        pygame.display.flip()

    @staticmethod
    def screen_side(control):
        return control.side.T    # From the camera image back to the player's view


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--sim", action="store_true", help="Use the MuJoCo simulation instead of the robot")
    parser.add_argument("--ideal", action="store_true", help="Simulation: without the robot's delays and noise")
    parser.add_argument("--side", choices=list(SIDES), default="bottom",
                        help="The side of the camera image at which you sit (default: bottom)")
    parser.add_argument("--ball-speed", type=float, default=2.0, help="Ball speed in cm/s, 1 to 12 (default: 2)")
    parser.add_argument("--max-tilt", type=float, default=1.5,
                        help="Without the assist: maximum tilt in degrees, 0.5 to 5 (default: 1.5)")
    parser.add_argument("--no-assist", action="store_true", help="Start with the assist off")
    parser.add_argument("--auto-speed", type=float, default=2.0,
                        help="Ball speed for solving the maze in cm/s, 1 to 12 (default: 2)")
    parser.add_argument("--log", default="", help="Write the measurements and commands of every frame to this CSV file")
    args, _ = parser.parse_known_args()    # ros2 launch adds its own arguments

    board = SimBoard(realistic=not args.ideal) if args.sim else RobotBoard()
    pygame.init()
    window = Window(f"CyberRunner manual control ({board.name})", (640, 480) if args.sim else None)
    control = ManualControl(board, KeyboardInput(), args.side, float(np.clip(args.max_tilt, 0.5, 5.0)),
                            float(np.clip(args.ball_speed, 1.0, 12.0)) / 100, not args.no_assist,
                            float(np.clip(args.auto_speed, 1.0, 12.0)) / 100, open(args.log, "w") if args.log else None)
    frame = 0
    try:
        running = True
        while running and (args.sim or rclpy.ok()):
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    running = False
                elif event.type == pygame.KEYDOWN:
                    if event.key in (pygame.K_ESCAPE, pygame.K_q):
                        running = False
                    elif event.key == pygame.K_p:
                        control.toggle_auto()
                    elif event.key == pygame.K_t:
                        control.toggle_assist()
                    elif event.key == pygame.K_r:
                        board.new_ball()
                    elif event.key in (pygame.K_PLUS, pygame.K_EQUALS, pygame.K_KP_PLUS):
                        control.faster(1)
                    elif event.key in (pygame.K_MINUS, pygame.K_KP_MINUS):
                        control.faster(-1)
            control.step()
            frame += 1
            if frame % 2 == 0:    # 30 fps is enough for the display
                window.draw(control, board.picture())
    except KeyboardInterrupt:
        pass
    finally:
        if args.sim or rclpy.ok():
            control.stop()
        if control.log is not None:
            control.log.close()
        board.close()
        pygame.quit()


if __name__ == "__main__":
    main()

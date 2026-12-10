"""
Run the MuJoCo CyberRunner simulation (sim_env.py) with a simple controller, optionally in the MuJoCo viewer.

    source /opt/ros/jazzy/setup.bash && source ~/cyberrunner_ws/install/setup.bash
    ~/cyberrunner_ws/virtual_env/bin/python -m cyberrunner_dreamer.sim_demo                 # path follower, in the viewer
    ~/cyberrunner_ws/virtual_env/bin/python -m cyberrunner_dreamer.sim_demo --policy random
    ~/cyberrunner_ws/virtual_env/bin/python -m cyberrunner_dreamer.sim_demo --no-viewer --episodes 5
    ~/cyberrunner_ws/virtual_env/bin/python -m cyberrunner_dreamer.sim_demo --realistic     # delayed, noisy sensing
    ~/cyberrunner_ws/virtual_env/bin/python -m cyberrunner_dreamer.sim_demo --obs-delay 30 --pos-noise 0.1
    ~/cyberrunner_ws/virtual_env/bin/python -m cyberrunner_dreamer.sim_demo --realistic --obs-delay 15

Sensing: ideal unless --realistic or a sensor option is given. The sensor options set one part of the sensor model
each (the others stay ideal), or, with --realistic, replace that part of the preset.

Policies:
    follow  A hand-written path follower: steer the ball's velocity toward a point a little way ahead on the path.
            It sees what an agent sees: the observed ball position and plate angles (delayed and noisy with
            --realistic or the sensor options), with velocities by finite differences. Its gains are tuned for ideal sensing.
    zero    No action (the board stays roughly level).
    random  Uniform random actions.
"""
import argparse
import threading
import time

import gymnasium as gym
import mujoco
import numpy as np

import cyberrunner_dreamer  # noqa: F401  (registers the environments)

BALL_ACCEL = 9.80665 * 5.0 / 7.0   # m/s^2 per unit sin(tilt) for a solid ball rolling without slipping


class PathFollower:
    """
    Velocity-tracking controller: path -> desired ball velocity -> desired plate angles -> servo currents.

    The inner loop is a PD controller on the plate angles with friction compensation. Its gains come from the model
    (plate + reflected rotor inertia, torque per mA, gearbox friction) so that it keeps its bandwidth if the drive
    parameters in cyberrunner.xml change.
    """

    def __init__(self, env, speed=0.06, kv=6.0, bandwidth=30.0, damping=0.9, lookahead=2, max_tilt_deg=4.0):
        self.env = env
        self.speed = speed            # Target ball speed along the path (m/s)
        self.kv = kv                  # Velocity error -> acceleration gain (1/s)
        self.lookahead = lookahead    # Which of the observation's path points to aim at (each is 12 mm further on)
        self.max_tilt = np.deg2rad(max_tilt_deg)
        self.prev_pos = None
        self.prev_angles = None

        # Plate angle loop, per axis (alpha, beta): current = J/g * (w^2 * error - 2 z w * rate) + friction compensation
        m, d = env.model, env.data
        mujoco.mj_forward(m, d)
        M = np.zeros((m.nv, m.nv))
        mujoco.mj_fullM(m, d, M)
        dofs = np.array([env._y_rot_dof, env._x_rot_dof])
        gear = m.actuator_gear[[env._act_alpha, env._act_beta], 0]       # Plate torque per mA
        inertia_per_ma = M[dofs, dofs] / gear                             # mA per rad/s^2
        self.kp = inertia_per_ma * bandwidth ** 2                         # mA/rad
        self.kd = inertia_per_ma * 2.0 * damping * bandwidth              # mA/(rad/s)
        self.friction_ma = m.dof_frictionloss[dofs] / gear                # mA that just overcomes the dry friction

    def reset(self):
        self.prev_pos = None
        self.prev_angles = None

    def __call__(self, obs):
        # The latest observation before normalization: what the (simulated) state estimator reported
        env = self.env
        states = env.obs["states"]
        angles, pos = states[:2], states[2:4]
        vel = np.zeros(2) if self.prev_pos is None else (pos - self.prev_pos) / env.dt
        rate = np.zeros(2) if self.prev_angles is None else (angles - self.prev_angles) / env.dt
        self.prev_pos, self.prev_angles = pos, angles

        # Desired velocity: toward a point ahead on the path, slowing down when it is close
        target = env.obs["goal"].reshape(-1, 2)[self.lookahead]   # Relative to the ball (m), before normalization
        dist = np.linalg.norm(target)
        v_des = target / dist * min(self.speed, 4.0 * dist) if dist > 1e-6 else np.zeros(2)

        # Desired acceleration -> plate angles. +alpha rolls the ball toward -x, +beta toward -y
        acc = np.clip(self.kv * (v_des - vel) / BALL_ACCEL, -1.0, 1.0)
        angles_des = np.clip(-np.arcsin(acc), -self.max_tilt, self.max_tilt)

        # Servo currents that drive the plate to the desired angles
        pd = self.kp * (angles_des - angles) - self.kd * rate
        current = pd + self.friction_ma * np.tanh(pd / self.friction_ma)
        return np.clip(current / env.max_current, -1.0, 1.0)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--policy", choices=["follow", "zero", "random"], default="follow")
    parser.add_argument("--episodes", type=int, default=3)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--no-viewer", action="store_true", help="Run without the 3D viewer, as fast as possible")
    parser.add_argument("--speed", type=float, default=1.0, help="Playback speed in the viewer (1.0 = real time)")
    parser.add_argument("--layout", action="store_true", help="Also show the 2D layout view of CyberrunnerGym")
    parser.add_argument("--ball-image", action="store_true", help="Also show the 64x64 ball image the agent sees")
    sensing = parser.add_argument_group("sensor model")
    sensing.add_argument("--realistic", action="store_true",
                         help="Delayed, noisy sensing like the real robot (CyberrunnerSimGym.REALISTIC_SENSING)")
    sensing.add_argument("--obs-delay", type=float, metavar="MS", help="Age of each observation (ms)")
    sensing.add_argument("--action-delay", type=float, metavar="MS", help="Delay from an action to the servos (ms)")
    sensing.add_argument("--pos-noise", type=float, metavar="MM", help="Ball position noise, std per axis (mm)")
    sensing.add_argument("--angle-noise", type=float, metavar="DEG", help="Plate angle noise, std (degrees)")
    sensing.add_argument("--dropout", type=float, metavar="P",
                         help="Probability that a frame misses the ball (0-1); 5 misses in a row end the episode")
    args = parser.parse_args()

    from cyberrunner_dreamer.sim_env import CyberrunnerSimGym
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
    s = {k: sensor.get(k, 0.0) for k in ("obs_delay", "action_delay", "pos_noise", "angle_noise", "dropout_prob")}
    print(f"Sensing: obs delay {1e3 * s['obs_delay']:g} ms, action delay {1e3 * s['action_delay']:g} ms, "
          f"position noise {1e3 * s['pos_noise']:g} mm, angle noise {np.degrees(s['angle_noise']):g} deg, "
          f"dropout {s['dropout_prob']:g}" + ("" if sensor else " (ideal)"))
    env = gym.make(
        "cyberrunner_dreamer:cyberrunner-sim-v0",
        render_mode="human" if args.layout else None,
        render_image=args.ball_image or args.policy != "follow",
        **sensor,
    ).unwrapped

    rng = np.random.default_rng(args.seed)
    follower = PathFollower(env)
    policies = {
        "follow": follower,
        "zero": lambda obs: np.zeros(2),
        "random": lambda obs: rng.uniform(-1.0, 1.0, size=2),
    }
    policy = policies[args.policy]

    viewer = None
    viewer_threads = []
    if not args.no_viewer:
        import mujoco.viewer
        before = set(threading.enumerate())
        viewer = mujoco.viewer.launch_passive(env.model, env.data)
        viewer_threads = [t for t in threading.enumerate() if t not in before]
        viewer.cam.lookat[:] = [16.6, 14.3, -2.0]
        viewer.cam.distance, viewer.cam.elevation, viewer.cam.azimuth = 55.0, -60.0, 90.0

    if args.ball_image:
        import cv2

    results = []
    try:
        for episode in range(args.episodes):
            obs, _ = env.reset(seed=args.seed + episode)
            follower.reset()
            best = 0.0
            info = {"success": False, "in_hole": False}
            while True:
                tick = time.time()
                if viewer is not None and not viewer.is_running():
                    break
                obs, reward, terminated, truncated, info = env.step(policy(obs))
                best = max(best, info["path_fraction"])

                if viewer is not None:
                    viewer.sync()
                    time.sleep(max(0.0, env.dt / args.speed - (time.time() - tick)))
                if args.ball_image:
                    cv2.imshow("Ball image", cv2.resize(obs["image"], (256, 256), interpolation=cv2.INTER_NEAREST))
                    cv2.waitKey(1)
                if terminated or truncated:
                    break
            closed = viewer is not None and not viewer.is_running()
            results.append((best, info["success"], info["in_hole"]))
            if closed:
                print("Viewer closed.")
                break
            if viewer is not None:
                time.sleep(1.0)   # Show the final state for a moment
    finally:
        if viewer is not None:
            # close() only asks the viewer's render thread to stop. Wait until it has destroyed its window: exiting
            # while it still draws makes glfw.terminate (run at exit) pull the window from under it, and the process
            # then crashes or hangs on an X error (GLXBadDrawable).
            viewer.close()
            for thread in viewer_threads:
                thread.join(timeout=5.0)
        env.close()

    print("=" * 40)
    for i, (best, success, in_hole) in enumerate(results):
        outcome = "goal" if success else ("hole" if in_hole else "stopped")
        print(f"Episode {i + 1}: {100 * best:5.1f} % of the path, {outcome}")


if __name__ == "__main__":
    main()

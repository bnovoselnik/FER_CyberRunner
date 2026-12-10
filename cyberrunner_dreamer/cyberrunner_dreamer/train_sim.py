"""
Train DreamerV3 in the MuJoCo simulation of CyberRunner (cyberrunner-sim-v0) instead of on the robot.

    source /opt/ros/jazzy/setup.bash && source ~/cyberrunner_ws/install/setup.bash
    ros2 run cyberrunner_dreamer train_sim                          # ideal sensing, same settings as `train`
    ros2 run cyberrunner_dreamer train_sim --realistic              # delayed, noisy sensing like the real robot
    ros2 run cyberrunner_dreamer train_sim --size small --realistic --obs-delay 15
    ros2 run cyberrunner_dreamer train_sim --logdir ~/cyberrunner_logs/sim/<run>   # continue a run

By default it uses the settings of `train` on the robot (configs 'cyberrunner' and 'large', train ratio 128, replay
size 1e6), so that results in the simulation say something about training on the robot. As there, the agent plays
one episode, then trains on the replay buffer before the next one. The simulation doesn't run in real time: it waits
for the agent, so a slow GPU makes training take longer but doesn't change what the agent experiences.

The large model needs more than 4 GB of GPU memory to train. On a smaller GPU (e.g. a 4 GB GTX 1650), use --size small.

Options that this script doesn't know are passed on to DreamerV3, e.g. `--batch_size 8` or `--jax.prealloc False`.
The sensor model is saved in the log directory (sim_env.json); continuing a run with a different one is refused.
"""
import argparse
import json
import os
from datetime import datetime

import gymnasium as gym

import cyberrunner_dreamer  # noqa: F401  (registers the environments)
from cyberrunner_dreamer.sim_env import add_sensor_args, describe_sensing, sensor_kwargs_from_args

# The sensor model is passed to the environment by registering it under its own id: DreamerV3 creates environments
# from a task name, and the 'cyberrunner_sim' config creates them in this process, where the registration is known.
TRAIN_ENV_ID = "cyberrunner-sim-train-v0"


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--logdir", help="Log directory (default: ~/cyberrunner_logs/sim/<date and time>). "
                                         "An existing one continues that run from its checkpoint")
    parser.add_argument("--size", choices=["small", "medium", "large"], default="large",
                        help="DreamerV3 model size (default: large, as on the robot)")
    parser.add_argument("--train-ratio", type=float, default=128.0,
                        help="Replayed steps trained on per environment step (default: 128, as on the robot)")
    parser.add_argument("--steps", type=float, help="Stop after this many environment steps (default: no limit)")
    parser.add_argument("--seed", type=int, default=1)
    add_sensor_args(parser)
    args, dreamer_args = parser.parse_known_args(argv)

    sensor = sensor_kwargs_from_args(args, parser)
    log_dir = os.path.expanduser(
        args.logdir or os.path.join("~/cyberrunner_logs/sim", datetime.now().strftime("%Y-%m-%d_%H-%M-%S")))

    # Record the simulation settings with the run, and don't continue a run with different ones
    settings = {"env": "cyberrunner-sim-v0", "sensor": sensor}
    settings_file = os.path.join(log_dir, "sim_env.json")
    if os.path.exists(settings_file):
        with open(settings_file) as f:
            previous = json.load(f)
        if previous != json.loads(json.dumps(settings)):
            parser.error(f"{log_dir} was trained with sensing: {describe_sensing(previous.get('sensor', {}))}. "
                         f"Use the same sensor options to continue it, or a new --logdir.")
    os.makedirs(log_dir, exist_ok=True)
    with open(settings_file, "w") as f:
        json.dump(settings, f, indent=2)

    print(f"Sensing: {describe_sensing(sensor)}")
    print(f"Log directory: {log_dir}")
    gym.register(TRAIN_ENV_ID, entry_point="cyberrunner_dreamer.sim_env:CyberrunnerSimGym", kwargs=sensor)

    dreamer_argv = [
        "--configs", "cyberrunner", "cyberrunner_sim", args.size,
        "--task", f"gym_cyberrunner_dreamer:{TRAIN_ENV_ID}",
        "--logdir", log_dir,
        "--seed", str(args.seed),
        "--replay_size", "1e6",
        "--run.script", "train",
        "--run.train_ratio", str(args.train_ratio),
        "--run.save_every", "20",
        "--run.log_every", "10",
        "--jax.policy_devices", "0",
        "--jax.train_devices", "0",
    ]
    if args.steps is not None:
        dreamer_argv += ["--run.steps", str(args.steps)]
    dreamer_argv += dreamer_args

    from dreamerv3.train import main as train
    train(dreamer_argv)


if __name__ == "__main__":
    main()

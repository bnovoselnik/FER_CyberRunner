Simulation
=====

CyberRunner includes a MuJoCo simulation of the labyrinth. You can use it to try controllers and agents without the robot.

* `cyberrunner_mujoco/` holds the MuJoCo model: the board, walls, frame, ball and the two tilt servos.
* `cyberrunner_dreamer/cyberrunner_dreamer/sim_env.py` defines `CyberrunnerSimGym`, a Gymnasium environment registered as `cyberrunner-sim-v0`. It subclasses the real robot's environment (`CyberrunnerGym`, `cyberrunner-ros-v0`) and replaces only the connection to the robot. The observation and action spaces, path, reward and termination are the same as on the robot.
* `cyberrunner_dreamer/cyberrunner_dreamer/sim_demo.py` runs the simulated environment in the MuJoCo viewer with a simple controller.
* `cyberrunner_dreamer/cyberrunner_dreamer/train_sim.py` trains DreamerV3 in the simulation.

!!! note "Note"

    The servo and tilt model was fitted to the robot on 2026-12-22. The ball's motion has not been compared with the robot yet (see [Limitations](#limitations)).

## Installation

Follow [Installation](03_installation.md), including the optional MuJoCo step:

    source ~/cyberrunner_ws/virtual_env/bin/activate
    pip install mujoco "numpy<2"

Then build the workspace with `--symlink-install`. The environment finds the model through the source tree. To load a different model file, set `CYBERRUNNER_MUJOCO_XML` to its path.

## Running the demo

Source ROS and the workspace. The environment reads the maze path from the package's share directory.

    source /opt/ros/jazzy/setup.bash
    source ~/cyberrunner_ws/install/setup.bash
    ~/cyberrunner_ws/virtual_env/bin/python -m cyberrunner_dreamer.sim_demo

This opens the MuJoCo viewer. A hand-written path follower steers the ball through the maze. Close the viewer window or press Ctrl+C in the terminal to stop. The main options are:

| Option | Meaning |
| --- | --- |
| `--policy follow\|zero\|random` | Path follower (default), no action, or uniform random actions |
| `--episodes N`, `--seed S` | Number of episodes and the random seed |
| `--no-viewer` | Run without the viewer, as fast as possible |
| `--speed X` | Playback speed in the viewer (1.0 = real time) |
| `--layout` | Also show the 2D layout view of `CyberrunnerGym` |
| `--ball-image` | Also show the 64 × 64 ball image the agent sees |

### Sensor model

By default, sensing is ideal: each observation holds the exact, current ball position and plate angles. The sensor options make the observation look like what the state estimator reports on the robot:

| Option | Meaning | `--realistic` value |
| --- | --- | --- |
| `--obs-delay MS` | Age of each observation | 38 ms (measured) |
| `--action-delay MS` | Delay from an action to the servos | 12 ms (9 ms measured, 3 ms estimated) |
| `--pos-noise MM` | Ball position noise, standard deviation per axis | 0.1 mm (measured) |
| `--angle-noise DEG` | Plate angle noise, standard deviation | 0.05° (measured) |
| `--dropout P` | Probability that a frame misses the ball | 6e-4 (measured) |

`--realistic` turns on all five parts with the values above. Each option sets one part and leaves the others ideal. Combined with `--realistic`, an option replaces that part of the preset. For example:

    ~/cyberrunner_ws/virtual_env/bin/python -m cyberrunner_dreamer.sim_demo --realistic
    ~/cyberrunner_ws/virtual_env/bin/python -m cyberrunner_dreamer.sim_demo --obs-delay 30 --pos-noise 0.1
    ~/cyberrunner_ws/virtual_env/bin/python -m cyberrunner_dreamer.sim_demo --realistic --obs-delay 15

The noise and dropout values were measured from manual runs on the robot, and the delays with the mounted motors. The path follower's gains are tuned for ideal sensing, and it usually loses the ball in a hole with the full `--realistic` preset.

## Training in the simulation

`train_sim` trains DreamerV3 in the simulated environment, with the same settings as `train` on the robot: the `cyberrunner` and `large` configs, a train ratio of 128 and a replay buffer of 10⁶ steps. As on the robot, the agent plays one episode and then trains on the replay buffer before the next one. The simulation doesn't run in real time; it waits for the agent. A slower GPU makes training take longer, but it doesn't change what the agent experiences.

    source /opt/ros/jazzy/setup.bash
    source ~/cyberrunner_ws/install/setup.bash
    ros2 run cyberrunner_dreamer train_sim --realistic

It takes the [sensor options](#sensor-model) of the demo; without them, sensing is ideal. Its other options are:

| Option | Meaning |
| --- | --- |
| `--logdir DIR` | Log directory. The default is `~/cyberrunner_logs/sim/<date and time>`. Give an existing one to continue that run from its checkpoint. |
| `--size small\|medium\|large` | DreamerV3 model size (default `large`, as on the robot) |
| `--train-ratio R` | Replayed steps trained on per environment step (default 128, as on the robot) |
| `--steps N` | Stop after N environment steps (default: no limit) |
| `--seed S` | Random seed |

Options that `train_sim` doesn't know are passed on to DreamerV3, e.g. `--batch_size 8`. The sensor settings are saved in the log directory as `sim_env.json`, and continuing a run with different ones is refused.

!!! note "GPU memory"

    The `large` model needs more than 4 GB of GPU memory to train; on a 4 GB GTX 1650 it fails with `RESOURCE_EXHAUSTED`. Use `--size small` on such a GPU. There, a training step of the small model takes about 1.6 s, so at a train ratio of 128 the simulation advances by about 18,000 steps per hour. The first training step also compiles the model, which takes a few minutes. A lower `--train-ratio` trains faster per environment step, but the results are then less comparable with training on the robot.

Follow the training with TensorBoard:

    tensorboard --logdir ~/cyberrunner_logs/sim

`episode/score` is the reward per episode, and `stats/sum_log_reward` is the progress reward. The environment also prints each episode's end reason (goal, hole, off the path, not detected, or the 3000-step limit) in the terminal.

## Using the environment in code

    import gymnasium as gym
    import cyberrunner_dreamer  # registers the environments
    from cyberrunner_dreamer.sim_env import CyberrunnerSimGym

    env = gym.make("cyberrunner-sim-v0")   # ideal sensing
    # env = gym.make("cyberrunner-sim-v0", **CyberrunnerSimGym.REALISTIC_SENSING)
    obs, info = env.reset(seed=0)
    obs, reward, terminated, truncated, info = env.step(env.action_space.sample())

The constructor also takes `obs_delay`, `action_delay` (s), `pos_noise` (m), `angle_noise` (rad) and `dropout_prob` individually. It also takes `control_hz` (default 60), `hole_radius`, `start_noise` and `render_image`, and passes any other argument on to `CyberrunnerGym`. The docstrings in `sim_env.py` describe them.

## The model

* **Servos.** Each tilt axis is driven by a model of a current-controlled DYNAMIXEL XL330-M077-T. An action of ±1 is ±100 mA of Goal Current, as on the robot, and at most 60 mA for lowering alpha further below −8°. The model converts current to plate torque with the datasheet torque constant (0.215 N·m stall torque at 1.47 A, 5 V). The environment limits the torque with the servo's speed–torque line (383 rpm no-load speed) and with the 1750 mA current limit. The servo turns 10.4 (alpha) or 12.7 (beta) times as far as the plate. The drive has a friction of 30 mA at rest, which nearly vanishes once the servo turns (stick-slip), and a friction that grows with speed. The ratios were measured on the robot, and the friction and inertia fitted to current pulses. The values and their sources are in `cyberrunner.xml`.
* **Joint limits.** The plate tilts from −9.4° to 9.1° (alpha) and from −6.8° to 6.0° (beta), where the board stops on the robot, with stiff, critically damped limits, so fast or random actions don't launch the ball.
* **Holes.** MuJoCo collides the ball with the convex hull of the board mesh, so the ball would roll over the holes. Instead, the environment ends the episode when the ball's centre comes within `hole_radius` (7.5 mm) of a hole centre.
* **Units.** The model uses centimetres and grams. The environment converts to metres for observations.

## Limitations

* The elastic cords between the servos and the plate are not modelled. On the robot they can slip, and the alpha axis follows its servo up to about 30 ms later than beta does.
* The masses come from CAD geometry and nominal densities. The ball's rolling and its contact with the walls have not been compared with the robot.

## Viewing and regenerating the model

To view the model on its own, run, in `cyberrunner_mujoco/`:

    python -m mujoco.viewer --mjcf=cyberrunner.xml

The generated assets (the wall geometry in `cyberrunner_walls.xml` and the maze and marker images in `assets/`) are in the repository. To regenerate them after changing the layout, run `python generate_assets.py` in `cyberrunner_mujoco/` (it needs Pillow). The steps to recreate the board mesh are in `cyberrunner_mujoco/sources/How to create board_mesh.obj.txt`.

# cyberrunner_dreamer

The Gymnasium environments and the DreamerV3 training scripts for CyberRunner.

| File | Contents |
| --- | --- |
| `cyberrunner_dreamer/env.py` | `CyberrunnerGym` (`cyberrunner-ros-v0`): the real robot, through ROS. It gets observations from the state estimator and sends current commands to the Dynamixel node. |
| `cyberrunner_dreamer/sim_env.py` | `CyberrunnerSimGym` (`cyberrunner-sim-v0`): the same task in the MuJoCo model in `cyberrunner_mujoco/`, with an optional sensor model (delay, noise, dropouts). |
| `cyberrunner_dreamer/sim_demo.py` | Runs the simulation in the MuJoCo viewer with a path follower or random actions. |
| `cyberrunner_dreamer/path.py`, `data/path_0002_hard.pkl` | The path through the maze, used for progress, reward and cheating detection. |
| `cyberrunner_dreamer/cyberrunner_layout.py`, `layout_renderer.py` | The maze layout and the 2D layout view. |
| `cyberrunner_dreamer/train.py`, `train_parallel.py`, `eval.py` | Training and evaluation with DreamerV3 on the real robot. |
| `cyberrunner_dreamer/train_sim.py` | Training with DreamerV3 in the simulation. |
| `cyberrunner_dreamer/manual_control.py` | Drives the ball by hand with the keyboard, on the robot or in the simulation. |
| `cyberrunner_dreamer/test_motors.py` | Drives one axis of the real robot at full current and prints the plate's tilt rate. It still uses the old Gym `reset`/`step` return values. |
| `launch/train_launch.xml` | Starts the camera, state estimation, Dynamixel and training nodes. |
| `launch/manual_launch.xml` | Starts the camera, state estimation, Dynamixel and manual control nodes. |

Executables: `ros2 run cyberrunner_dreamer train`, `train_sim`, `train_parallel`, `eval`, `manual` and `test`. The simulation demo runs as a module:

```bash
source /opt/ros/jazzy/setup.bash && source ~/cyberrunner_ws/install/setup.bash
~/cyberrunner_ws/virtual_env/bin/python -m cyberrunner_dreamer.sim_demo --help
```

See [docs/05_train.md](../docs/05_train.md) for training, [docs/08_manual_control.md](../docs/08_manual_control.md) for manual control and [docs/07_simulation.md](../docs/07_simulation.md) for the simulation.

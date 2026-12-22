# cyberrunner_mujoco

A MuJoCo model of the CyberRunner labyrinth (BRIO, hard layout): the board with its holes and walls, the frame, the ball, the calibration markers, and two tilt servos modelled as current-controlled DYNAMIXEL XL330-M077-T motors.

This folder is not a ROS package. The simulated Gymnasium environment `cyberrunner-sim-v0` in `cyberrunner_dreamer` loads `cyberrunner.xml` from here. See [docs/07_simulation.md](../docs/07_simulation.md) to run it.

| File | Contents |
| --- | --- |
| `cyberrunner.xml` | The MJCF model. Units are centimetres and grams. The `tilt` default class and the `<custom>` numerics hold the servo parameters and their sources. |
| `cyberrunner_walls.xml` | The wall geoms, included by `cyberrunner.xml`. Generated. |
| `assets/` | The board mesh and the maze and marker images. |
| `cyberrunner_layout.py` | The maze layout (walls and holes, in metres) that `generate_assets.py` reads. |
| `generate_assets.py` | Generates `cyberrunner_walls.xml` and the images in `assets/`. |
| `sources/` | FreeCAD and Blender files for the board mesh, and the steps to recreate `assets/board_mesh.obj`. |

To view the model, run in this folder:

```bash
python -m mujoco.viewer --mjcf=cyberrunner.xml
```

The generated files are in the repository. After changing the layout, regenerate them in this folder with `python generate_assets.py` (needs Pillow).

The ball collides with the convex hull of the board mesh, so it does not fall into the holes in MuJoCo. The simulated environment detects holes geometrically instead. The knob ratios, tilt ranges, friction and drive inertia were measured on or fitted to the robot on 2026-12-22.

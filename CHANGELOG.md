# Change Log

## Unreleased (FER_CyberRunner)

Changes in this fork, on top of STAC_CyberRunner:

- Camera: TechNexion VCS-AR0234-C at 1920 × 1200, captured as MJPEG at 60 fps (uncompressed video stalled when the computer was busy); OpenCV limited to 4 threads in `cam_publisher.py`.
- Guided OpenCV camera calibration (`cyberrunner_camera/scripts/calibrate_camera.py`) that writes the state estimator's calibration file.
- Ball HSV thresholds recalibrated for the new camera.
- MuJoCo simulation environment `cyberrunner-sim-v0` (`CyberrunnerSimGym`) with the interface of the real robot, current-controlled XL330-M077-T servo model, optional sensor model (delay, noise, dropouts) and a viewer demo (`sim_demo`).
- DreamerV3 training in the simulation (`ros2 run cyberrunner_dreamer train_sim`, config `cyberrunner_sim`).
- `CyberrunnerGym` ends an episode only after `max_missed_frames` (5) consecutive frames without a ball detection.
- `cyberrunner_dynamixel`: the motors stop by themselves (bus watchdog, 200 ms) if the node dies, and the node sets the currents to 0 when no command arrives for 0.5 s. The board reset gives up after 4 s, on missing or invalid board angles, or when the board moves the wrong way. `joystick.py` now publishes continuously.
- The state estimator reports NaN board angles when it doesn't find all 4 markers on the board, instead of angles from stale marker positions. `CyberrunnerGym` counts such frames as frames without a ball detection.
- `CyberrunnerGym` retries a failed board reset, and raises an error after 3 failures in a row.
- `CyberrunnerGym`: maximum servo current lowered from 200 to 100 mA, and to 60 mA for lowering alpha further below -8°, because the cords that couple the servos to the board slip at higher currents.
- Simulation fitted to the robot: knob ratio, tilt range, friction (stick-slip and speed-dependent) and drive inertia per axis, and measured delays in the `--realistic` sensor preset.
- Manual control with the keyboard, on the robot or in the simulation (`ros2 run cyberrunner_dreamer manual`, `manual_launch.xml`).
- A PD controller that solves the maze (key `P` in the manual control). It frees a stuck ball with short kicks, avoids exciting the board's swinging, and corrects for the measured unevenness of the board (`data/board_slopes.npz`).
- The Dynamixel node accepts servo velocities (`cyberrunner_dynamixel/servo_velocity`), and no longer crashes when it exits.
- New parts to 3D-print: motor shaft couplers V4 and V5, which are clamped to the labyrinth shaft with M2 bolts instead of being fitted with heat, motor mounting brackets with the FER logo, and a bracket for the TechNexion camera.
- The motor brackets are attached to the labyrinth with M4 bolts in threaded wood inserts.
- The camera scaffolding is attached to the labyrinth with T-nuts and M4 bolts, without a 3D-printed part.
- Documentation updated for this fork.

Changes in STAC_CyberRunner, on top of CyberRunner v0.1.0, include Ubuntu 24.04 and ROS 2 Jazzy, the migration to Gymnasium, pinned DreamerV3 dependencies, the MuJoCo model of the labyrinth, and a reworked Dynamixel node and board reset.

## v0.1.0 (2024-10-21)
 
**Initial release.**

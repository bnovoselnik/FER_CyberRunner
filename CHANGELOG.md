# Change Log

## Unreleased (FER_CyberRunner)

Changes in this fork, on top of STAC_CyberRunner:

- Camera: TechNexion VCS-AR0234-C at 1920 × 1200, captured as uncompressed UYVY at 60 fps; OpenCV limited to 4 threads in `cam_publisher.py`.
- Guided OpenCV camera calibration (`cyberrunner_camera/scripts/calibrate_camera.py`) that writes the state estimator's calibration file.
- Ball HSV thresholds recalibrated for the new camera.
- MuJoCo simulation environment `cyberrunner-sim-v0` (`CyberrunnerSimGym`) with the interface of the real robot, current-controlled XL330-M077-T servo model, optional sensor model (delay, noise, dropouts) and a viewer demo (`sim_demo`).
- DreamerV3 training in the simulation (`ros2 run cyberrunner_dreamer train_sim`, config `cyberrunner_sim`).
- `CyberrunnerGym` ends an episode only after `max_missed_frames` (5) consecutive frames without a ball detection.
- Documentation updated for this fork.

Changes in STAC_CyberRunner, on top of CyberRunner v0.1.0, include Ubuntu 24.04 and ROS 2 Jazzy, the migration to Gymnasium, pinned DreamerV3 dependencies, the MuJoCo model of the labyrinth, and a reworked Dynamixel node and board reset.

## v0.1.0 (2024-10-21)
 
**Initial release.**

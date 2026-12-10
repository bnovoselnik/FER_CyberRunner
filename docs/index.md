# CyberRunner Documentation

Welcome to the CyberRunner docs! Here you'll find tutorials and other useful information to get you started with CyberRunner.

These docs describe FER_CyberRunner, a fork of <a href="https://github.com/BKaropczyc/STAC_CyberRunner" target="_blank">STAC_CyberRunner</a>, which is a fork of the original <a href="https://github.com/thomasbi1/cyberrunner" target="_blank">CyberRunner</a>.

## Requirements

* Ubuntu 24.04 with ROS 2 Jazzy
* A USB 3 port for the camera
* GPU: min. 1x RTX 2080 Super (for training)
* MATLAB is optional. It is only needed if you calibrate the camera with OCamCalib instead of the guided OpenCV tool.

## Tutorials

* [Hardware Setup](01_hardware_setup.md): Build your own CyberRunner robot.
* [Reload Mechanism](02_reload.md): Add an automatic reload mechanism to your CyberRunner robot.
* [Installation](03_installation.md): Install all necessary dependencies and the CyberRunner software stack.
* [Initial Configuration](04_initial_config.md): Calibrate the camera and configure the motors.
* [Train](05_train.md): Let CyberRunner learn to play the labyrinth game.
* [Troubleshooting](06_troubleshooting.md): Fix common issues.
* [Simulation](07_simulation.md): Run the MuJoCo simulation of CyberRunner, without the robot.

!!! note "Note"

    This project is under active development.

<!-- !!! Potential addition

    Video tutorials? This applies to software and configuration as well -->

# FER_CyberRunner

This is the FER fork of CyberRunner. It builds on [STAC_CyberRunner](https://github.com/BKaropczyc/STAC_CyberRunner) by Brett Karopczyc, which is itself a fork of the original [CyberRunner](https://github.com/thomasbi1/cyberrunner) by Thomas Bi. See [What is different in this fork](#what-is-different-in-this-fork) below.

[![CyberRunner](https://i.imgur.com/voNwSro.gif)](https://youtu.be/zQMKfuWZRdA)

CyberRunner is an AI robot whose task is to learn how to play the popular and widely accessible labyrinth marble game. It is able to beat the best human player with only 6 hours of practice.

This repository contains all necessary code and documentation to build your own CyberRunner robot, and let the robot learn to solve the maze!

**Original author: Thomas Bi <br />
With contributions by: Ethan Marot, Tim Flückiger, Cara Koepele, Aswin Ramachandran <br />
STAC_CyberRunner fork: Brett Karopczyc**

To learn more:
* [Project website](https://cyberrunner.ai)
* [Video](https://youtu.be/zQMKfuWZRdA)
* [Paper](https://arxiv.org/abs/2312.09906)

## Overview

![Method](https://i.imgur.com/a9JeV7V.png)

CyberRunner exploits recent advances in model-based reinforcement learning and its ability to make informed decisions about potentially successful behaviors by planning into the future. The robot learns by collecting experience. While playing the game, it captures observations and receives rewards based on its performance, all through the “eyes” of a camera looking down at the labyrinth. A memory is kept of the collected experience. Using this memory, the model-based reinforcement learning algorithm learns how the system behaves, and based on its understanding of the game it recognizes which strategies and behaviors are more promising. Consequently, the way the robot uses the two motors – its “hands” – to play the game is continuously improved. Importantly, the robot does not stop playing to learn; the algorithm runs concurrently with the robot playing the game. As a result, the robot keeps getting better, run after run.


## What is different in this fork

Compared with the original CyberRunner:

* **Ubuntu 24.04 and ROS 2 Jazzy** instead of Ubuntu 22.04 (from STAC_CyberRunner).
* **Gymnasium** instead of Gym, with DreamerV3 dependency versions pinned for stability (from STAC_CyberRunner).
* **TechNexion VCS-AR0234-C camera** at 1920 × 1200, captured as uncompressed UYVY at 60 fps and scaled to 640 × 400 for state estimation. The ball colour thresholds are recalibrated for this camera.
* **Guided OpenCV camera calibration** ([cyberrunner_camera/README.md](cyberrunner_camera/README.md)). MATLAB and OCamCalib are no longer required.
* **MuJoCo simulation** of the labyrinth ([cyberrunner_mujoco](cyberrunner_mujoco/README.md), from STAC_CyberRunner) and a simulated Gymnasium environment, `cyberrunner-sim-v0`, with the same interface as the real robot. It models the XL330-M077-T servos as current-controlled motors and can add sensor delay, noise and dropouts. See [Simulation](docs/07_simulation.md).
* Episodes end only after 5 consecutive frames without a ball detection (`max_missed_frames`), not on the first missed frame.

## Documentation

To get started, read the [docs in this repository](docs/index.md). The [original CyberRunner docs](http://cyberrunner.readthedocs.io/) describe the upstream project and do not cover the changes above.

## Citing
If you use this work in an academic context, please cite the following publication:

* T. Bi, R. D'Andrea,
**"Sample-Efficient Learning to Solve a Real-World Labyrinth Game Using Data-Augmented Model-Based Reinforcement Learning"**, 2024 IEEE International Conference on Robotics and Automation (ICRA). ([PDF](https://arxiv.org/abs/2312.09906))

         @inproceedings{bi2024sample,
          title={Sample-efficient learning to solve a real-world labyrinth game using data-augmented model-based reinforcement learning},
          author={Bi, Thomas and D’Andrea, Raffaello},
          booktitle={2024 IEEE International Conference on Robotics and Automation (ICRA)},
          pages={7455--7460},
          year={2024},
          organization={IEEE}
        }

## License
The source code is released under an [AGPL-3.0 license](LICENSE).

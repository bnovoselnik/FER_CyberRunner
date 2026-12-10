Train
=====

!!! note "GPU"

    `train` uses the `large` DreamerV3 model, which needs more than 4 GB of GPU memory (see [Requirements](index.md#requirements)).

1. Open four terminal windows. For each, navigate to the CyberRunner workspace and source the workspace.

        cd ~/cyberrunner_ws
        source virtual_env/bin/activate
        source install/setup.bash

2. In terminal 1 run

        ros2 run cyberrunner_camera cam_publisher.py

    The camera defaults to `/dev/video0`. To use another device, add it as an argument, e.g. `cam_publisher.py /dev/video2`.

3. In terminal 2 run

        ros2 run cyberrunner_state_estimation estimator_sub

4. In terminal 3 run 

        ros2 run cyberrunner_dynamixel cyberrunner_dynamixel

    The U2D2 defaults to `/dev/ttyUSB0`. To use another port, add it as an argument.

5. In terminal 4 run

        ros2 run cyberrunner_dreamer train
        
    and wait until you see the first logs for step 0.

6. Place the ball at the starting location on the labyrinth. CyberRunner will start playing the game.

Instead of steps 1 to 5, you can start all four nodes, each in its own terminal window, with

        ros2 launch cyberrunner_dreamer train_launch.xml

The launch file takes the arguments `video_dev:=/dev/video0` and `servo_dev:=/dev/ttyUSB0`.

!!! note "Note"

    These steps train on the real robot (`cyberrunner-ros-v0`). To train in the MuJoCo simulation instead, without the robot, see [Training in the simulation](07_simulation.md#training-in-the-simulation).

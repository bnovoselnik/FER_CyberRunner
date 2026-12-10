Initial Configuration
=====

Before we can start using CyberRunner, we need to first **calibrate the camera** and **configure the motors**. These steps have to be taken only once. 

## Camera Calibration

In order for the position of the ball within the labyrinth to be tracked, we need to first calibrate the camera.

For the TechNexion VCS-AR0234-C, use the [guided OpenCV calibration tool](https://github.com/bnovoselnik/FER_CyberRunner/blob/master/cyberrunner_camera/README.md). It captures at 1920 × 1200, the resolution that `cam_publisher.py` uses. The publisher resizes the full frame to 640 × 400 for marker selection and state estimation.

1. Close `cam_publisher.py` and any other program that uses the camera, then run the guide from the workspace root:

        python3 src/FER_CyberRunner/cyberrunner_camera/scripts/calibrate_camera.py --cyberrunner

    Follow the instructions in the window. The tool's README describes the chessboard and the options.

2. When the guide reports **Calibration complete — validation passed**, it saves `calib_results_cyberrunner.txt` next to `calibration.xml` in a new subfolder of `calibrations/`. Copy that TXT to the state estimation package:

        cp calibrations/<session>/calib_results_cyberrunner.txt src/FER_CyberRunner/cyberrunner_state_estimation/calib/calib_results_cyberrunner.txt

    Replace `<session>` with the subfolder the guide created.

3. Install the calibration file by running, in the workspace root,

        colcon build --symlink-install
        source install/setup.bash

### Alternative: OCamCalib (MATLAB)

The original CyberRunner used the <a href="https://sites.google.com/site/scarabotix/ocamcalib-omnidirectional-camera-calibration-toolbox-for-matlab" target="_blank">OCamCalib MATLAB toolbox</a>. The state estimator reads the same file format, so you can still use it instead of the guided tool.

1. Follow the steps <a href="https://sites.google.com/site/scarabotix/ocamcalib-omnidirectional-camera-calibration-toolbox-for-matlab" target="_blank">here</a> to obtain the calibration results for your camera. Take the calibration pictures at 1920 × 1200.

    !!! warning "Disclaimer"

        The **Find Center** step is computationally intensive and may get stuck. In this case, update `PP` in both instances of the function `lsqlin()` to `sparse(PP)`. This should speed up the process. For more details, the bug fix is identified in <a href="https://groups.google.com/g/ocamcalib-toolbox/c/ZgVP4LHd-6w?pli=1" target="_blank">this thread</a>.

2. Save the calibration results by clicking on **Export Data** in the OCamCalib GUI. This will create the file `calib_results.txt` in your MATLAB workspace.

3. Copy the `calib_results.txt` file as `calib_results_cyberrunner.txt` to your ROS workspace with

        cp <path_to_matlab_workspace>/calib_results.txt <path_to_cyberrunner_ws>/src/FER_CyberRunner/cyberrunner_state_estimation/calib/calib_results_cyberrunner.txt

    Replace `<path_to_matlab_workspace>` and `<path_to_cyberrunner_ws>` with the path to your MATLAB workspace and your CyberRunner ROS workspace, respectively.

4. Install the calibration file as in step 3 above.

## Marker positions

The state estimator relies on approximately knowing the location of the blue markers within the image. To obtain these positions follow these steps.

1. Open two terminal windows, navigate to the CyberRunner workspace and source the workspace.

2. In the first terminal, run the camera script

        ros2 run cyberrunner_camera cam_publisher.py

3. In the second terminal, run the select markers script and follow the instructions in the terminal

        ros2 run cyberrunner_state_estimation select_markers
        

## Motor Configuration

Both motors need a unique ID, a baud rate of 1 Mbps and operating mode 0 (Current Control Mode). **ID 1** is the front motor, which tilts the longer edge of the labyrinth. **ID 2** is the other motor, which tilts the shorter edge.

### Option 1: Dynamixel Wizard

1. Install [Dynamixel Wizard 2.0](https://emanual.robotis.com/docs/en/software/dynamixel/dynamixel_wizard2/).
2. Temporarily disconnect the front motor (the motor on the longer side of the labyrinth). Connect the U2D2 to your host PC and ensure that the motors are turned on by pressing the power switch on the U2D2 Power Hub Board.
3. In the Dynamixel Wizard, press **Scan** until the motor is found.
4. Assign **ID 2** to the connected motor, set the baud rate to 1M, and set the operating mode to 0 (Current Control Mode). Make sure to click **Save** after each change.
5. Reconnect the front motor.
6. Press **Scan** again.
7. For the newly connected motor, assign **ID 1**, and apply the same changes as for the other motor.

### Option 2: dynamixel_config

The `dynamixel_config` tool of this repository sets the IDs, the baud rate, the operating mode and a few other settings (temperature limit, PWM limit, shutdown conditions and velocity gains). It asks you to plug in one motor at a time.

!!! note "Note"

    The tool talks to the motors at 1 Mbps, so it only finds motors that are already set to 1 Mbps. New XL330 motors are set to 57,600 bps. For those, set the baud rate with the Dynamixel Wizard first, or use the Wizard for the whole configuration.

1. Connect the U2D2 to your host PC and turn on the motors with the power switch on the U2D2 Power Hub Board.
2. Source the workspace and run the tool. The port defaults to `/dev/ttyUSB0`:

        ros2 run cyberrunner_dynamixel dynamixel_config /dev/ttyUSB0

3. Follow the instructions in the terminal.

Troubleshooting
=====

### Finding the center coordinate in OCamCalib is slow

See this [discussion](https://groups.google.com/g/ocamcalib-toolbox/c/ZgVP4LHd-6w).

### The camera publisher warns about a slow frame rate

`cam_publisher.py` prints `WARNING: Slow image generation` when it gets fewer than 50 fps. Check that:

* The camera is connected to a USB 3 port. The images are sent compressed (MJPEG): uncompressed video at this size stopped for up to 1.6 s when the computer was busy.
* No other program uses the camera.
* The cable is in good condition. Lost USB frames lower the frame rate.

The publisher limits OpenCV to 4 threads. With all CPU cores busy converting frames, the stream stalled for about 1.6 s at a time.

### Camera images are shifted or corrupted

Set the UVC driver to drop incomplete frames, as described in [Installation](03_installation.md#configure-the-camera-driver).

### The ball is not detected

The ball detector uses HSV colour thresholds (`cyberrunner_state_estimation/cyberrunner_state_estimation/core/detection.py`), calibrated for the blue marble, the TechNexion VCS-AR0234-C and the lighting in our lab. With a different camera, ball or lighting, recalibrate them. One way is the slider tool `hsv_calib.py`. Run it while `cam_publisher.py` is running and after the marker positions are selected:

        python3 -m cyberrunner_state_estimation.hsv_calib

Then copy the values into `BALL_HSV_RANGES` in `detection.py`.

An episode ends with `BALL OR MARKERS NOT DETECTED` after 5 consecutive frames without the ball or without all 4 markers on the board (`max_missed_frames` in `CyberrunnerGym`). A single missed frame is tolerated.

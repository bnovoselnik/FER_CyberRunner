# cyberrunner_camera

## Guided calibration of the TechNexion VCS-AR0234-C

To calibrate the camera used for ball tracking, run the guide from the workspace root. Close
`cam_publisher.py` and any other programs that use the camera first.

```bash
python3 src/FER_CyberRunner/cyberrunner_camera/scripts/calibrate_camera.py --cyberrunner
```

By default the guide captures at 1920 × 1200, the same as with the `--cyberrunner` option.
The publisher scales the full frame down to 640 × 400 for marker selection and state estimation.
The `--720p` option is available for the older capture mode. In both modes the guide requests MJPG at 60 fps over V4L2. `cam_publisher.py` captures uncompressed UYVY instead. The calibration does not depend on the pixel format, only on the resolution and the lens settings.
The guide shows the frame rate reported by the driver and checks the dimensions of the
received images. It finds the camera by name. If needed, add `--device /dev/video0`.
After the package is built, `ros2 run cyberrunner_camera calibrate_camera.py --cyberrunner` is also available.
The standalone Python tool uses OpenCV 4 with the `estimateChessboardSharpness` function, NumPy, Tk and Pillow ImageTk.

1. Prepare a flat, rigid board. The default chessboard has **9 × 7 squares**, i.e.
   **8 × 6 inner corners**. Measure the side of one square on the paper.
   If it differs from 23 mm, pass e.g. `--square-mm 25`. For a different grid,
   adjust `--cols` and `--rows`. Set the focus at the working distance.
2. Click **Start**. A dot marks the measured center of the grid. Move it into the yellow
   box, follow the instruction for distance or tilt, and briefly hold the board still. The guide
   automatically accepts a detected, sharp and stable pose and then shows the next one.
3. After 12 poses the guide computes the lens parameters. **Four new validation
   poses** follow. In each, it determines the board's pose from half of the corners, then
   measures the error between the predicted and observed positions on the remaining corners.
4. **Calibration complete — validation passed** means the guide's working thresholds
   were met. The root mean square (RMS) error may be at most 1 px on the calibration
   captures and at most 1 px on validation, and at most 1.5 px for any single validation pose.
   A smaller value means better agreement, in pixels of the source image. If it fails,
   look at the number of the worst pose, fix the focus or secure the paper, and click
   **Repeat procedure**. Ball-tracking accuracy in millimeters requires a separate measurement on the maze.

A successful session saves an OpenCV file `calibration.xml` containing the camera matrix,
distortion coefficients and the measured errors in a new subfolder of the
`calibrations/` folder. You can choose the location with `--output`. Alongside the XML, the guide saves
`calib_results_cyberrunner.txt` in the format read by the state estimator.
To apply it, copy that TXT to
`src/FER_CyberRunner/cyberrunner_state_estimation/calib/calib_results_cyberrunner.txt`
and run `colcon build --packages-select cyberrunner_state_estimation`.
Use the same lens settings and capture mode as during calibration.

#!/usr/bin/env python3
import time
import sys

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2


class CamPublisher(Node):
    def __init__(self, device, display=True):
        super().__init__("cyberrunner_camera")

        self.publisher = self.create_publisher(Image, "cyberrunner_camera/image", 1)
        self.br = CvBridge()

        # Limit OpenCV's thread pool. With all cores (20 on the lab PC) busy converting 1920x1200 frames,
        # the UVC stream stalls for ~1.6 s at a time (34 fps on average). With 4 threads it holds 60 fps,
        # and the conversion is also fastest (0.8 ms vs 1.0 ms with 20 threads).
        cv2.setNumThreads(4)

        self.cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            raise SystemExit(f"Cannot open device: {device}")

        # Setup the video capture settings
        # Uncompressed UYVY: converting a frame takes ~2 ms, versus ~12 ms to decode MJPEG at this size,
        # and there are no compression artifacts. 1920x1200 UYVY at 60 fps needs USB 3 (~2.2 Gbit/s).
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc('U', 'Y', 'V', 'Y'))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 1200)
        self.cap.set(cv2.CAP_PROP_FPS, 60)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 10)
        self.cap.set(cv2.CAP_PROP_CONVERT_RGB, 0)   # Raw UYVY; converted explicitly below

        # Keep track of how quickly we're publishing images
        frame_count = 0
        previous = time.time()

        while rclpy.ok():
            # Read in the next image
            ret, raw = self.cap.read()
            if not ret:
                raise SystemExit("Failed to obtain camera image.")

            if raw.size != 1920 * 1200 * 2:
                raise SystemExit(f"Calibration requires 1920x1200 UYVY, camera returned {raw.shape} ({raw.size} bytes).")
            frame = cv2.cvtColor(raw.reshape(1200, 1920, 2), cv2.COLOR_YUV2BGR_UYVY)
            frame = cv2.resize(frame, (640, 400), interpolation=cv2.INTER_AREA)

            # Publish this image as a ROS message
            msg = self.br.cv2_to_imgmsg(frame)
            self.publisher.publish(msg)

            # Display the image, if desired
            if display:
                cv2.imshow("Camera", frame)
                cv2.waitKey(1)

            frame_count += 1

            # Check the image processing speed
            now = time.time()
            dur = now - previous
            if dur >= 2.0:     # Calculate the fps every ~2 seconds
                fps = frame_count / dur
                if fps < 50.0:
                    print(f"WARNING: Slow image generation: {fps:0.2f} fps")

                # Reset our count
                frame_count = 0
                previous = now
        self.cap.release()


def main(args=None):
    # Check for 'nodisplay' flag
    args = sys.argv[1:]
    display = not("nodisplay" in args)
    if "nodisplay" in args:
        args.remove("nodisplay")

    # Determine the device to display
    device = "/dev/video0" if not args else args[0]
    print("Using device: {}. To use a different device use the command-line argument, e.g.,\n"
          "ros2 run cyberrunner_camera cam_publisher.py /dev/video* [nodisplay]".format(device))

    # Start our ROS node
    rclpy.init(args=args)
    _ = CamPublisher(device, display)
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()

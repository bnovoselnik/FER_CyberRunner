#!/usr/bin/env python3
import sys
from pathlib import Path
import threading

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2


class VideoPublisher(Node):
    """
    This node provides functionality for publishing the frames of a video file instead of the USB camera.
    It is useful when developing code without physical access to the robot, and when debugging issues
    with the state-estimation code.
    """

    MIN_EXPECTED_VIDEO_FPS = 50
    MAX_EXPECTED_VIDEO_FPS = 60

    def __init__(self, video_file, repeat=True, display=True):
        super().__init__("cyberrunner_camera")

        # Create our publisher and OpenCV bridge
        self.publisher = self.create_publisher(Image, "cyberrunner_camera/image", 1)
        self.br = CvBridge()

        # Open the video file
        cap = cv2.VideoCapture(video_file)
        if not cap.isOpened():
            print(f"Error: Could not open video file: {video_file}")
            sys.exit(1)
        self.file_name = Path(video_file).name

        # Verify the video meets our requirements
        video_width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        video_height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        source_size = (video_width, video_height)
        if source_size not in ((1920, 1200), (640, 400), (1280, 720), (640, 360)):
            sys.exit(f"Unsupported video size {video_width}x{video_height}. "
                     "Expected 1920x1200, 640x400, 1280x720 or 640x360.")

        video_fps = int(cap.get(cv2.CAP_PROP_FPS))
        if (video_fps < self.MIN_EXPECTED_VIDEO_FPS) or (video_fps > self.MAX_EXPECTED_VIDEO_FPS):
            print("WARNING: For learning, the video signal should have a frame rate of approximately 55 fps.\n"
                  f"The provided video has a frame rate of {video_fps} fps.")

        # Define a publish rate for this node based on the FPS of the video file
        self.publish_rate = self.create_rate(video_fps)

        # Call spin() on this node in a separate thread
        # The node must be constantly processing events for rate.sleep() to work correctly
        thread = threading.Thread(target=rclpy.spin, args=(self,), daemon=True)
        thread.start()

        # Publish the provided video frame by frame
        while True:
            # Read the next frame of the video
            ret, frame = cap.read()

            # If we reached the end of the video...
            if not ret:
                # If we should repeat, re-open the file. Otherwise, exit.
                if repeat:
                    cap = cv2.VideoCapture(video_file)
                    ret, frame = cap.read()
                else:
                    break

            if source_size == (1920, 1200):
                frame = cv2.resize(frame, (640, 400), interpolation=cv2.INTER_AREA)
            elif source_size in ((1280, 720), (640, 360)):
                # Preserve the original geometry for recordings made with the 16:9 camera mode.
                if source_size == (1280, 720):
                    frame = cv2.resize(frame, (640, 360))
                frame = cv2.copyMakeBorder(frame, 20, 20, 0, 0, cv2.BORDER_CONSTANT, 0)

            # Convert the frame to a ROS image message and publish it
            msg = self.br.cv2_to_imgmsg(frame)
            self.publisher.publish(msg)

            # Display the frame
            if display:
                cv2.imshow(self.file_name, frame)
                cv2.waitKey(1)

            # Wait to publish the next frame to maintain our desired rate
            self.publish_rate.sleep()


def main(args=None):
    # Ensure a video file was specified
    if len(sys.argv) < 2:
        print(f"Usage: Supply the name of the video file as a command-line argument, e.g.,\n"
               "ros2 run cyberrunner_camera video_publisher.py <path/to/video/file> [norepeat] [nodisplay]")
        sys.exit(1)

    # Get the name of the video file to use
    video_file = sys.argv[1]
    print(f"Using video file: {video_file}")

    # Check for 'norepeat' and 'nodisplay' flags
    repeat = not("norepeat" in sys.argv[2:])
    display = not("nodisplay" in sys.argv[2:])

    # Start our ROS node
    rclpy.init(args=args)
    _ = VideoPublisher(video_file, repeat, display)
    rclpy.shutdown()


if __name__ == "__main__":
    main()

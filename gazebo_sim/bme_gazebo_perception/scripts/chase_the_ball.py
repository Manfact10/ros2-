#!/usr/bin/env python3
"""
OpenCV image processing node for the bme_gazebo_perception package.

This node (FEATURE 3 - OpenCV) subscribes to the /camera/image topic coming
from the RGBD camera (FEATURE 1), converts each ROS Image message to an OpenCV
frame using cv_bridge, runs a red-ball detection pipeline (RGB thresholding,
contour finding, centroid computation) and publishes Twist commands on
/cmd_vel so the robot chases the ball.

It also overlays the intermediate processing results (mask, contour, crosshair)
as small thumbnails on the main camera frame so the user can see what the
detection pipeline is doing in real time.

Press 'q' in the OpenCV window to stop the node.
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
import cv2
import numpy as np
import threading


class ImageSubscriber(Node):
    def __init__(self):
        super().__init__('image_subscriber')

        # Subscribe with a queue size of 1 so we only ever process the latest
        # frame (drop older ones instead of building up a backlog).
        self.subscription = self.create_subscription(
            Image,
            'camera/image',
            self.image_callback,
            1
        )

        # Publisher for velocity commands used to chase the ball
        self.publisher = self.create_publisher(Twist, 'cmd_vel', 10)

        # ROS <-> OpenCV bridge
        self.bridge = CvBridge()

        # Latest frame storage, protected by a lock because the spin thread
        # and the display thread both access it.
        self.latest_frame = None
        self.frame_lock = threading.Lock()

        # Flag used to gracefully stop the spin thread
        self.running = True

        # Run rclpy.spin in a separate thread so image_callback keeps receiving
        # frames even while process_image() is busy in the display thread.
        self.spin_thread = threading.Thread(target=self.spin_thread_func)
        self.spin_thread.start()

    def spin_thread_func(self):
        """Separate thread function for rclpy spinning."""
        while rclpy.ok() and self.running:
            rclpy.spin_once(self, timeout_sec=0.05)

    def image_callback(self, msg):
        """Callback function to receive and store the latest frame."""
        with self.frame_lock:
            self.latest_frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")

    def display_image(self):
        """Main loop to process and display the latest frame."""
        cv2.namedWindow("frame", cv2.WINDOW_NORMAL)
        cv2.resizeWindow("frame", 800, 600)

        while rclpy.ok():
            if self.latest_frame is not None:
                # Process the current image and get the visualization overlays
                mask, contour, crosshair = self.process_image(self.latest_frame)

                # Overlay small thumbnails on the main camera image
                result = self.add_small_pictures(self.latest_frame, [mask, contour, crosshair])

                cv2.imshow("frame", result)
                self.latest_frame = None  # Clear the frame after displaying

            if cv2.waitKey(1) & 0xFF == ord('q'):
                self.running = False
                break

        cv2.destroyAllWindows()
        self.running = False

    def process_image(self, img):
        """Image processing task: detect a red ball and chase it."""
        msg = Twist()
        msg.linear.x = 0.0
        msg.linear.y = 0.0
        msg.linear.z = 0.0
        msg.angular.x = 0.0
        msg.angular.y = 0.0
        msg.angular.z = 0.0

        rows, cols = img.shape[:2]

        # Split into R, G, B channels (OpenCV uses BGR by default)
        R, G, B = self.convert2rgb(img)

        # Threshold the red channel to find the red ball
        redMask = self.threshold_binary(R, (220, 255))
        stackedMask = np.dstack((redMask, redMask, redMask))
        contourMask = stackedMask.copy()
        crosshairMask = stackedMask.copy()

        # Find contours in the binary mask (return value depends on OpenCV version)
        (contours, hierarchy) = cv2.findContours(redMask.copy(), 1, cv2.CHAIN_APPROX_NONE)

        # Find the biggest contour (if any)
        if len(contours) > 0:

            c = max(contours, key=cv2.contourArea)
            M = cv2.moments(c)

            # Avoid ZeroDivisionError when m00 is 0
            if M["m00"] != 0:
                cx = int(M["m10"] / M["m00"])
                cy = int(M["m01"] / M["m00"])
            else:
                cx, cy = 0, 0

            # Draw contour and centroid
            cv2.drawContours(contourMask, contours, -1, (0, 255, 0), 10)
            cv2.circle(contourMask, (cx, cy), 5, (0, 255, 0), -1)

            # Draw crosshair (red) and image-center line (blue)
            cv2.line(crosshairMask, (cx, 0), (cx, rows), (0, 0, 255), 10)
            cv2.line(crosshairMask, (0, cy), (cols, cy), (0, 0, 255), 10)
            cv2.line(crosshairMask, (int(cols / 2), 0), (int(cols / 2), rows), (255, 0, 0), 10)

            # Chase the ball: rotate toward it if it is not centered, otherwise drive forward
            if abs(cols / 2 - cx) > 20:
                msg.linear.x = 0.0
                if cols / 2 > cx:
                    msg.angular.z = 0.2
                else:
                    msg.angular.z = -0.2
            else:
                msg.linear.x = 0.2
                msg.angular.z = 0.0

        else:
            msg.linear.x = 0.0
            msg.angular.z = 0.0

        # Publish velocity command
        self.publisher.publish(msg)

        return redMask, contourMask, crosshairMask

    # Split a BGR image into separate R, G, B channels
    def convert2rgb(self, img):
        R = img[:, :, 2]
        G = img[:, :, 1]
        B = img[:, :, 0]
        return R, G, B

    # Threshold an image to a binary mask (0 or 255)
    def threshold_binary(self, img, thresh=(200, 255)):
        binary = np.zeros_like(img)
        binary[(img >= thresh[0]) & (img <= thresh[1])] = 1
        return binary * 255

    # Overlay small thumbnails of the processed images on the top row of the main image
    def add_small_pictures(self, img, small_images, size=(80, 60)):

        rows, cols = img.shape[:2]
        x_base_offset = 10
        y_base_offset = 5

        x_offset = x_base_offset
        y_offset = y_base_offset

        for small in small_images:
            small = cv2.resize(small, size)
            if len(small.shape) == 2:
                small = np.dstack((small, small, small))

            # Clip to image boundaries to avoid shape mismatch
            y_end = min(y_offset + size[1], rows)
            x_end = min(x_offset + size[0], cols)
            img[y_offset: y_end, x_offset: x_end] = small[:y_end - y_offset, :x_end - x_offset]

            x_offset += size[0] + x_base_offset

        return img

    def stop(self):
        """Stop the node and the spin thread."""
        self.running = False
        self.spin_thread.join()


def main(args=None):
    print("OpenCV version: %s" % cv2.__version__)

    rclpy.init(args=args)
    node = ImageSubscriber()

    try:
        node.display_image()
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

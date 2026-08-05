import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CompressedImage
from cv_bridge import CvBridge
import cv2
import queue


class CompressedImagePublisher(Node):
    def __init__(self):
        super().__init__('compressed_image_pub')

        self.bridge = CvBridge()

        # Frame queue
        self.image_queue = queue.Queue(maxsize=2)

        # Subscribe to raw image
        self.create_subscription(
            Image,
            '/camera/color/image_raw',
            self.image_callback,
            1
        )

        # Publisher for compressed image
        self.publisher = self.create_publisher(
            CompressedImage,
            '/camera/image/compressed',
            10
        )

        # Timer for output FPS
        self.timer = self.create_timer(0.1, self.timer_callback)  # ~30 FPS

    def image_callback(self, ros_image):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(ros_image, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f"Failed to convert image: {e}")
            return

        # Keep queue small to avoid latency
        if self.image_queue.full():
            self.image_queue.get()

        self.image_queue.put(cv_image)

    def timer_callback(self):
        if self.image_queue.empty():
            return

        frame = self.image_queue.get()

        # Compress to JPEG
        ret, encoded = cv2.imencode('.jpg', frame)
        if not ret:
            return

        msg = CompressedImage()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.format = "jpeg"
        msg.data = encoded.tobytes()

        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = CompressedImagePublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

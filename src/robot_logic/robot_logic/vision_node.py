import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

import cv2
import numpy as np


class VisionNode(Node):
    def __init__(self):
        super().__init__('vision_node')

        self.get_logger().info("Starting")

        self.sub = self.create_subscription(
            Image,
            '/camera/image_raw',
            self.vision_callback,
            10
        )

        self.cv_bridge = CvBridge()
        self.counter = 0

    def vision_callback(self, raw_image: Image):
        frame = self.cv_bridge.imgmsg_to_cv2(
            raw_image,
            desired_encoding='bgr8'
        )

        self.counter += 1

        if self.counter % 30 == 0:
            self.get_logger().info(
                f"min={frame.min()} max={frame.max()} "
                f"mean={frame.mean():.2f}"
            )

        cv2.imshow('Raw Camera', frame)
        cv2.waitKey(1)


def main(args=None):
    rclpy.init(args=args)

    node = VisionNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    cv2.destroyAllWindows()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
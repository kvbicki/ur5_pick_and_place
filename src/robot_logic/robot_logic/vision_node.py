import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import Point
from cv_bridge import CvBridge

import cv2
import numpy as np

class VisionNode(Node):
    def __init__(self):
        super().__init__('vision_node')
        self.get_logger().info("Starting")

        self.sub = self.create_subscription(Image, '/camera/image_raw',self.vision_callback,10)
        self.pub = self.create_publisher(Point, '/target_position', 30)
        self.cv_bridge = CvBridge()

    def vision_callback(self, raw_image: Image):
        self.get_logger().info("Dostałem klatkę!")
        frame = self.cv_bridge.imgmsg_to_cv2(
            raw_image,
            desired_encoding='bgr8'
        )

        hsv = cv2.cvtColor(
            frame,
            cv2.COLOR_BGR2HSV
        )
        hsv
        cv2.imshow('HSV', hsv)
        cv2.waitKey(1)

        lower_red1 = np.array([0, 100, 100])
        upper_red1 = np.array([10, 255, 255])
        
        lower_red2 = np.array([160, 100, 100])
        upper_red2 = np.array([179, 255, 255])

        mask1 = cv2.inRange(hsv, lower_red1, upper_red1)
        mask2 = cv2.inRange(hsv, lower_red2, upper_red2)

        mask = mask1 + mask2

        cv2.imshow('Mask', mask)
        cv2.waitKey(1)



def main(args=None):
    rclpy.init(args=args)
    node = VisionNode()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from moveit_msgs.msg import CollisionObject, AttachedCollisionObject
from cv_bridge import CvBridge
from geometry_msgs.msg import Point

import cv2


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
        self.pub = self.create_publisher(Point, '/target_position', 10)

        self.cv_bridge = CvBridge()

    def vision_callback(self, raw_image: Image):
        frame_bgr = self.cv_bridge.imgmsg_to_cv2(
            raw_image,
            desired_encoding='bgr8'
        )

        frame_hsv = cv2.cvtColor(
            frame_bgr,
            cv2.COLOR_BGR2HSV
        )

        lower1 = (0, 100, 100)
        upper1 = (10, 255, 255)

        lower2 = (170, 100, 100)
        upper2 = (179, 255, 255)

        mask1 = cv2.inRange(
            frame_hsv,
            lower1,
            upper1
        )

        mask2 = cv2.inRange(
            frame_hsv,
            lower2,
            upper2
        )


        mask = cv2.bitwise_or(mask1, mask2)

        contours, hierarchy = cv2.findContours(
            mask,
            cv2.RETR_TREE,
            cv2.CHAIN_APPROX_SIMPLE
        )

        if contours:

            contour = max(
                contours,
                key=cv2.contourArea
            )

            M = cv2.moments(contour)

            if M["m00"] != 0:
                cx = int(M["m10"] / M["m00"])
                cy = int(M["m01"] / M["m00"])

                # self.get_logger().info(
                #     f'Cx: {cx}, Cy: {cy}'
                # )
                scale = 0.00171
                world_x = 0.3 - (cy - 240) * scale
                world_y = 0.0 - (cx - 320) * scale

                point = Point()
                point.x = float(world_x)
                point.y = float(world_y)
                point.z = 0.0
                self.pub.publish(point)
                self.get_logger().info(
                    f'x: {world_x}, y: {world_y}'
                )
                cv2.drawContours(
                    frame_bgr,
                    [contour],
                    -1,
                    (0, 255, 0),
                    2
                )

                cv2.circle(
                    frame_bgr,
                    (cx, cy),
                    5,
                    (255, 0, 0),
                    -1
                )

        cv2.imshow('Camera', frame_bgr)
        cv2.imshow('Mask', mask)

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
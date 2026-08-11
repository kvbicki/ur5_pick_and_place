import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Point, PoseStamped
from moveit.planning import MoveItPy, PlanRequestParameters

class RobotController(Node):
    def __init__(self):
        super().__init__('simple_pick_place_node')

        self.get_logger().info("Starting")
        self.robot = MoveItPy(node_name="moveit_py_node")
        self.arm = self.robot.get_planning_component("ur_manipulator")

        self.create_subscription(Point, 
                                '/target_position',
                                self.target_callback,
                                10)
        
    def target_callback(self, msg):
        self.get_logger().info(f"Received target point: {msg.x}, {msg.y}, {msg.z}")

        goal_pose = PoseStamped()
        goal_pose.header.frame_id = 'base_link'

        goal_pose.pose.position.x = msg.x
        goal_pose.pose.position.y = msg.y
        goal_pose.pose.position.z = msg.z

        goal_pose.pose.orientation.x = 1.0
        goal_pose.pose.orientation.y = 0.0
        goal_pose.pose.orientation.z = 0.0
        goal_pose.pose.orientation.w = 0.0

        self.arm.set_goal_state(pose_stamped_msg=goal_pose, pose_link='tool0')
        self.arm.set_start_state_to_current_state()

        plan_result = self.arm.plan()

        if plan_result:
            self.get_logger().info("Planning successful, executing motion...")
            self.robot.execute(plan_result.trajectory, controllers=[])
        else:
            self.get_logger().error("Cannot compute path to this point!")

def main(args=None):
    rclpy.init(args=args)
    node = RobotController()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
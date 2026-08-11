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
        
    def plan_and_execute(
        self,
        single_plan_parameters=None,
        multi_plan_parameters=None,
    ):
        logger = self.get_logger()
        robot = self.robot
        planning_component = self.arm
        """A helper function to plan and execute a motion."""
        logger.info("Planning trajectory")
        if multi_plan_parameters is not None:
                plan_result = planning_component.plan(
                        multi_plan_parameters=multi_plan_parameters
                )
        elif single_plan_parameters is not None:
                plan_result = planning_component.plan(
                        single_plan_parameters=single_plan_parameters
                )
        else:
                plan_result = planning_component.plan()

        # execute the plan
        if plan_result:
                logger.info("Executing plan")
                robot_trajectory = plan_result.trajectory
                robot.execute(robot_trajectory, controllers=[])
        else:
                logger.error("Planning failed")

    def target_callback(self,msg):
        self.get_logger().info(f"Point {msg.x}, {msg.y}, {msg.z}")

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

        self.arm.set_start_state(configuration_name="ready")
        self.arm.set_goal_state(configuration_name="extended")
        plan_result = self.arm.plan()


        

    

def main(args=None):
    rclpy.init(args=args)
    node = RobotController()
    rclpy.spin(node)

    rclpy.shutdown()

if __name__ == '__main__':
    main()
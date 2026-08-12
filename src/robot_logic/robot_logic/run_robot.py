import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point, PoseStamped, Pose
from moveit_msgs.msg import CollisionObject, AttachedCollisionObject
from shape_msgs.msg import SolidPrimitive
from moveit.planning import MoveItPy
import time

class RobotController(Node):
    def __init__(self):
        super().__init__('pick_place_node')
        self.get_logger().info("Starting")
        self.robot = MoveItPy(node_name="moveit_py_node")
        self.arm = self.robot.get_planning_component("ur_manipulator")
        self.place_position = [-0.5, -0.2, 0.3]

        self.create_subscription(Point, '/target_position', self.target_callback, 10)
        self.scene_pub = self.create_publisher(CollisionObject,'/collision_object', 10)
        self.target_pub = self.create_publisher(AttachedCollisionObject,'/attached_collision_object', 10)
        
        time.sleep(1)
        self.spawn_table()
        self.spawn_place_target()

    def return_home(self):
        return_pose = PoseStamped()
        return_pose.header.frame_id = 'base_link'
        return_pose.pose.position.x = 0.2
        return_pose.pose.position.z = 0.6
        return_pose.pose.position.y = 0.4
        return_pose.pose.orientation.x = 1.0
        return_pose.pose.orientation.y = 0.0
        return_pose.pose.orientation.z = 0.0
        return_pose.pose.orientation.w = 0.0
        self.move_to_pose(return_pose)

    def spawn_place_target(self):
        target = CollisionObject()
        target.header.frame_id = 'base_link'
        target.id = 'target'
        target.operation = CollisionObject.ADD
        shape = SolidPrimitive()
        shape.type = SolidPrimitive.BOX
        shape.dimensions = [0.05, 0.05, 0.05]

        target_pose = Pose()
        target_pose.position.x = 0.3
        target_pose.position.y = 0.3
        target_pose.position.z = 0.2

        target.primitives.append(shape)
        target.primitive_poses.append(target_pose)

        self.scene_pub.publish(target)
        
    def spawn_table(self):
        table = CollisionObject()
        table.header.frame_id = 'base_link'
        table.id = 'table'
        table.operation = CollisionObject.ADD
        shape = SolidPrimitive()
        shape.type = SolidPrimitive.BOX
        shape.dimensions = [2.0, 2.0, 0.1]

        table_pose = Pose()
        table_pose.position.x = 0.0
        table_pose.position.y = 0.0
        table_pose.position.z = -0.05

        table.primitives.append(shape)
        table.primitive_poses.append(table_pose)

        self.scene_pub.publish(table)

    def move_to_pose(self, pose: PoseStamped):
        self.arm.set_goal_state(pose_stamped_msg=pose, pose_link='tool0')
        self.arm.set_start_state_to_current_state()
        plan_result = self.arm.plan()
        if plan_result:
            self.get_logger().info("Planning successful, executing motion")
            self.robot.execute(plan_result.trajectory, controllers=[])
        else:
            self.get_logger().error("Cannot compute path to this point")

    def place(self):
        x, y, z = self.place_position
        place_pose = PoseStamped()
        place_pose.header.frame_id = 'base_link'
        
        place_pose.pose.position.x = x
        place_pose.pose.position.y = y
        place_pose.pose.orientation.x = 1.0
        place_pose.pose.orientation.y = 0.0
        place_pose.pose.orientation.z = 0.0
        place_pose.pose.orientation.w = 0.0
        
        place_pose.pose.position.z = z + 0.1
        self.move_to_pose(place_pose)
        time.sleep(1)

        place_pose.pose.position.z = z + 0.05
        self.move_to_pose(place_pose)
        time.sleep(1)

        detach_msg = AttachedCollisionObject()
        detach_msg.link_name = 'tool0'
        detach_msg.object.id = 'target'
        detach_msg.object.operation = CollisionObject.REMOVE
        self.target_pub.publish(detach_msg)
        time.sleep(1)

        place_pose.pose.position.z = z + 0.1
        self.move_to_pose(place_pose)
        time.sleep(1)
        self.return_home()

    def pick(self, msg):
        goal_pose = PoseStamped()
        goal_pose.header.frame_id = 'base_link'
        goal_pose.pose.position.x = msg.x
        goal_pose.pose.position.y = msg.y
        goal_pose.pose.orientation.x = 1.0
        goal_pose.pose.orientation.y = 0.0
        goal_pose.pose.orientation.z = 0.0
        goal_pose.pose.orientation.w = 0.0

        goal_pose.pose.position.z = msg.z + 0.15
        self.move_to_pose(goal_pose)
        time.sleep(1)
        
        goal_pose.pose.position.z = msg.z + 0.05
        self.move_to_pose(goal_pose)
        time.sleep(1)
        
        attach_msg = AttachedCollisionObject()
        attach_msg.link_name = 'tool0'
        attach_msg.object.id = 'target'
        attach_msg.object.operation = CollisionObject.ADD
        self.target_pub.publish(attach_msg)
        time.sleep(1)
        
        goal_pose.pose.position.z = msg.z + 0.15
        self.move_to_pose(goal_pose)

    def target_callback(self, msg):
        self.get_logger().info(f"Received target point: {msg.x}, {msg.y}, {msg.z}")
        self.pick(msg)
        time.sleep(1)
        self.place()

def main(args=None):
    rclpy.init(args=args)
    node = RobotController()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
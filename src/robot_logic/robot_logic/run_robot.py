import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from geometry_msgs.msg import Point, PoseStamped, Pose
from moveit_msgs.msg import CollisionObject, AttachedCollisionObject
from shape_msgs.msg import SolidPrimitive
from moveit.planning import MoveItPy
from ros_gz_interfaces.srv import SetEntityPose
from ros_gz_interfaces.msg import Entity
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
import time

class RobotController(Node):
    def __init__(self):
        super().__init__('pick_place_node')
        self.get_logger().info("Starting")
        self.robot = MoveItPy(node_name="moveit_py_node")
        self.arm = self.robot.get_planning_component("ur_manipulator")
        self.place_position = [-0.5, -0.2, 0.3]

        self.main_cb_group = MutuallyExclusiveCallbackGroup()

        self.create_subscription(
            Point, 
            '/target_position', 
            self.target_callback, 
            10,
            callback_group=self.main_cb_group
        )
        
        self.scene_pub = self.create_publisher(CollisionObject, '/collision_object', 10)
        self.target_pub = self.create_publisher(AttachedCollisionObject, '/attached_collision_object', 10)
        
        self.set_pose_client = self.create_client(SetEntityPose, '/world/robot_world/set_pose')
        self.holding_cube = False

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.timer_cb_group = MutuallyExclusiveCallbackGroup()
        self.timer = self.create_timer(0.02, self.teleport_loop, callback_group=self.timer_cb_group)

        time.sleep(1)
        self.spawn_table()

    def teleport_loop(self):
        if self.holding_cube:
            try:
                t = self.tf_buffer.lookup_transform('base_link', 'tool0', rclpy.time.Time())
                req = SetEntityPose.Request()
                req.entity.name = 'red_cube'
                req.entity.type = Entity.MODEL
                req.pose.position.x = t.transform.translation.x
                req.pose.position.y = t.transform.translation.y
                req.pose.position.z = t.transform.translation.z - 0.05
                req.pose.orientation = t.transform.rotation
                
                self.set_pose_client.call_async(req)
            except Exception:
                pass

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
        detach_msg.object.id = 'red_cube'
        detach_msg.object.operation = CollisionObject.REMOVE
        self.target_pub.publish(detach_msg)
        
        self.holding_cube = False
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
        attach_msg.object.id = 'red_cube'
        attach_msg.object.operation = CollisionObject.ADD
        self.target_pub.publish(attach_msg)
        
        self.holding_cube = True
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
    
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
        
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
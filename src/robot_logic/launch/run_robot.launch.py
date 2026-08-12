import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

def generate_launch_description():
    ur_mappings = {
        "ur_type": "ur5e",
        "name": "ur"
    }

    ur_xacro_path = os.path.join(get_package_share_directory('ur_description'), 'urdf', 'ur.urdf.xacro')
    ur_srdf_path = os.path.join(get_package_share_directory('ur_moveit_config'), 'srdf', 'ur.srdf.xacro')

    moveit_config = (
        MoveItConfigsBuilder("ur", package_name="ur_moveit_config")
        .robot_description(file_path=ur_xacro_path, mappings=ur_mappings)
        .robot_description_semantic(file_path=ur_srdf_path, mappings=ur_mappings)
        .planning_pipelines(pipelines=["ompl"], default_planning_pipeline="ompl")
        .to_moveit_configs()
    )

    # Te dwa klucze są unikalne, więc system ich nie nadpisze.
    # 1. Mówi silnikowi MoveItCpp, żeby w ogóle włączył OMPL
    # 2. Daje domyślne parametry dla funkcji .plan()
    moveit_py_params = {
        "planning_pipelines": {
            "pipeline_names": ["ompl"]
        },
        "plan_request_params": {
            "planning_pipeline": "ompl",
            "planner_id": "RRTConnectkConfigDefault",
            "planning_attempts": 10,
            "planning_time": 10.0,
            "max_velocity_scaling_factor": 0.1,
            "max_acceleration_scaling_factor": 0.1
        }
    }

    robot_node = Node(
        package="robot_logic",
        executable="run_robot",
        name="moveit_py_node",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            moveit_py_params
        ]
    )

    return LaunchDescription([robot_node])
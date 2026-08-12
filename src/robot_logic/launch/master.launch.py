import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    my_pkg_dir = get_package_share_directory('robot_logic')
    ur_sim_dir = get_package_share_directory('ur_simulation_gz')
    ur_moveit_dir = get_package_share_directory('ur_moveit_config')

    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ur_sim_dir, 'launch', 'ur_sim_control.launch.py')),
        launch_arguments={'ur_type': 'ur5e'}.items()
    )

    moveit_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ur_moveit_dir, 'launch', 'ur_moveit.launch.py')),
        launch_arguments={'ur_type': 'ur5e', 'use_sim_time': 'true'}.items()
    )

    table_sdf = os.path.join(my_pkg_dir, 'models', 'table.sdf')
    spawn_table = TimerAction(
        period=5.0,
        actions=[
            Node(
                package='ros_gz_sim',
                executable='create',
                arguments=['-file', table_sdf, '-name', 'table'],
                output='screen'
            )
        ]
    )

    my_robot_logic = TimerAction(
        period=15.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(my_pkg_dir, 'launch', 'run_robot.launch.py'))
            )
        ]
    )

    return LaunchDescription([
        gazebo_launch,
        moveit_launch,
        spawn_table,
        my_robot_logic
    ])
import os
from pathlib import Path
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    # 1. Locate the package where the target launch file resides
    launch_file_path = PathJoinSubstitution([
        FindPackageShare('lab_irm_tf'),
        'launch',
        'omx_f_moveit_headless.launch.py'
    ])

    # Include the launch description
    included_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(launch_file_path)
    )

    # Run the lab_irm_tf node (after a short delay to ensure the MoveIt! node is up and running)
    my_node = Node(
        package='lab_irm_tf',
        executable='moveit_bridge',
        output='screen'
    )

    # Launch actions
    return LaunchDescription([
        included_launch,
        TimerAction(period=2.0, actions=[my_node])  # wait 5s for move_group
    ])
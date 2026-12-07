#!/usr/bin/env python3
import os
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    declared_arguments = [
        DeclareLaunchArgument(
            'use_sim',
            default_value='false',
            description='Whether to use simulation time',
        ),
    ]
    use_sim = LaunchConfiguration('use_sim')

    description_pkg = get_package_share_directory('open_manipulator_description')
    moveit_pkg = get_package_share_directory('open_manipulator_moveit_config')

    moveit_config = (
        MoveItConfigsBuilder(
            robot_name='omx_f', package_name='open_manipulator_moveit_config')
        .robot_description(
            os.path.join(description_pkg, 'urdf', 'omx_f', 'omx_f.urdf.xacro'))
        .robot_description_semantic(
            os.path.join(moveit_pkg, 'config', 'omx_f', 'omx_f.srdf'))
        .joint_limits(
            os.path.join(moveit_pkg, 'config', 'omx_f', 'joint_limits.yaml'))
        .trajectory_execution(
            os.path.join(moveit_pkg, 'config', 'omx_f', 'moveit_controllers.yaml'))
        .robot_description_kinematics(
            os.path.join(moveit_pkg, 'config', 'omx_f', 'kinematics.yaml'))
        .to_moveit_configs()
    )

    moveit_params = moveit_config.to_dict()
    moveit_params['publish_robot_description'] = False

    move_group_node = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        parameters=[
            moveit_params,
            {
            'use_sim_time': use_sim,
            'publish_robot_description': False,
            'publish_robot_description_semantic': True,
            }
        ],
    )

    return LaunchDescription(declared_arguments + [move_group_node])
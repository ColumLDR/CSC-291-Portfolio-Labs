#!/usr/bin/env python3
"""
Minimal launch for MoveIt IK without hardware.

Starts three nodes:
  robot_state_publisher  — publishes TF from the URDF so move_group can
                           resolve frame transforms used during IK.
  joint_state_publisher  — publishes zero/default joint positions on
                           /joint_states so robot_state_publisher has
                           values for non-fixed joints.  Replace this
                           node with a real hardware driver (or read
                           from motors directly) when actual positions
                           are needed.
  move_group             — provides /compute_ik and the rest of MoveIt.

No controller_manager or hardware interface is started, so /dev/ttyACM0
is free for direct Dynamixel access via robot.py.
"""
import os
from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    description_pkg = get_package_share_directory('open_manipulator_description')
    moveit_pkg     = get_package_share_directory('open_manipulator_moveit_config')

    moveit_config = (
        MoveItConfigsBuilder(
            robot_name='omx_f',
            package_name='open_manipulator_moveit_config',
        )
        .robot_description(
            os.path.join(description_pkg, 'urdf', 'omx_f', 'omx_f.urdf.xacro'))
        .robot_description_semantic(
            os.path.join(moveit_pkg, 'config', 'omx_f', 'omx_f.srdf'))
        .joint_limits(
            os.path.join(moveit_pkg, 'config', 'omx_f', 'joint_limits.yaml'))
        .robot_description_kinematics(
            os.path.join(moveit_pkg, 'config', 'omx_f', 'kinematics.yaml'))
        .to_moveit_configs()
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[moveit_config.robot_description],
    )

    # Publishes zero positions for all non-fixed joints.
    # These feed robot_state_publisher only.  lab_tg does not read them:
    # get_current_joints() reads the real positions from the servos.
    joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        output='screen',
    )

    move_group = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        parameters=[moveit_config.to_dict()],
    )

    return LaunchDescription([
        robot_state_publisher,
        joint_state_publisher,
        move_group,
    ])

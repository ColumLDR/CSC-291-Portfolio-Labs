from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    rviz_config = os.path.join(
        get_package_share_directory('lab_fk'),
        'lab_fk.rviz'
    )

    # Waits for joint_trajectory_executor to start then exit, meaning the robot
    # has finished moving to its initial position and is ready for teleop.
    wait_for_init = ExecuteProcess(
        cmd=[
            'bash', '-c',
            'until ros2 node list 2>/dev/null | grep -q joint_trajectory_executor;'
            ' do sleep 0.2; done;'
            ' until ! ros2 node list 2>/dev/null | grep -q joint_trajectory_executor;'
            ' do sleep 0.2; done'
        ],
        output='screen',
    )

    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    get_package_share_directory('open_manipulator_bringup'),
                    'launch',
                    'omx_f.launch.py'
                )
            )
        ),
        wait_for_init,
        RegisterEventHandler(
            OnProcessExit(
                target_action=wait_for_init,
                on_exit=[
                    Node(
                        package='open_manipulator_teleop',
                        executable='omx_f_teleop',
                        name='omx_f_teleop',
                        output='screen',
                        prefix='xterm -e',
                    ),
                    Node(
                        package='rviz2',
                        executable='rviz2',
                        name='rviz2',
                        arguments=['-d', rviz_config],
                        output='screen',
                    ),
                ]
            )
        ),
    ])

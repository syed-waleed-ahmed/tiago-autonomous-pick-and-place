"""What Tasks 2 and 3 share: Gazebo with TIAGo, the topic relays and Nav2 with the saved map."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource


def relay(source, target):
    """Repeat the messages of one topic on another one."""
    return ExecuteProcess(
        cmd=['ros2', 'run', 'topic_tools', 'relay', source, target,
             '--ros-args', '-p', 'use_sim_time:=true'],
        output='screen'
    )


def generate_launch_description():

    gazebo = ExecuteProcess(
        cmd=['ros2', 'launch', 'tiago_exam', 'tiago_exam.launch.py',
             'world_name:=group26', 'moveit:=true'],
        output='screen'
    )

    relays = TimerAction(period=5.0, actions=[
        relay('/mobile_base_controller/odom', '/odom'),
        relay('/scan_raw', '/scan'),
        relay('/nav_vel', '/mobile_base_controller/cmd_vel_unstamped'),
    ])

    nav2 = TimerAction(period=15.0, actions=[
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                get_package_share_directory('tiago_2dnav'),
                '/launch/tiago_nav_bringup.launch.py'
            ]),
            launch_arguments={
                'is_public_sim': 'false',
                'rviz': 'True',
                'slam': 'false',
                'map_path': os.path.expanduser('~/tiago_ws/my_map'),
                'use_sim_time': 'true',
            }.items()
        )
    ])

    return LaunchDescription([gazebo, relays, nav2])

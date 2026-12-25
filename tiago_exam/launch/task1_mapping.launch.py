"""Task 1: map the world with SLAM while explore_lite chooses where to drive, then save the map."""

import json
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource

# Joint positions in radians that keep the arm out of the view of the base laser.
ARM_FOLD = [2.6, -1.5, 0.6, 2.0, 1.2, -1.39, 2.0]


def relay(source, target):
    """Repeat the messages of one topic on another one."""
    return ExecuteProcess(
        cmd=['ros2', 'run', 'topic_tools', 'relay', source, target,
             '--ros-args', '-p', 'use_sim_time:=true'],
        output='screen'
    )


def generate_launch_description():

    map_path = os.path.expanduser('~/tiago_ws/map')
    os.makedirs(os.path.dirname(map_path), exist_ok=True)

    gazebo = ExecuteProcess(
        cmd=['ros2', 'launch', 'tiago_exam', 'tiago_exam.launch.py', 'world_name:=group26'],
        output='screen'
    )

    arm_goal = {
        'trajectory': {
            'joint_names': [f'arm_{number}_joint' for number in range(1, 8)],
            'points': [{'positions': ARM_FOLD, 'time_from_start': {'sec': 5}}],
        }
    }
    fold_arm = TimerAction(period=20.0, actions=[
        ExecuteProcess(
            cmd=['ros2', 'action', 'send_goal', '/arm_controller/follow_joint_trajectory',
                 'control_msgs/action/FollowJointTrajectory', json.dumps(arm_goal)],
            output='screen'
        )
    ])

    odom_relay = TimerAction(period=25.0, actions=[
        relay('/mobile_base_controller/odom', '/odom')
    ])

    cmd_vel_relay = TimerAction(period=30.0, actions=[
        relay('/nav_vel', '/mobile_base_controller/cmd_vel_unstamped')
    ])

    nav2_slam = TimerAction(period=40.0, actions=[
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                get_package_share_directory('tiago_2dnav'),
                '/launch/tiago_nav_bringup.launch.py'
            ]),
            launch_arguments={
                'is_public_sim': 'false',
                'rviz': 'True',
                'slam': 'True',
                'use_sim_time': 'true',
            }.items()
        )
    ])

    explore_lite = TimerAction(period=55.0, actions=[
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                get_package_share_directory('explore_lite'),
                '/launch/explore.launch.py'
            ]),
            launch_arguments={'use_sim_time': 'true'}.items()
        )
    ])

    # A fixed time, well after the exploration of the recorded world has ended.
    map_saver = TimerAction(period=475.0, actions=[
        ExecuteProcess(
            cmd=['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', map_path,
                 '--ros-args', '-p', 'save_map_timeout:=30.0', '-p', 'use_sim_time:=true'],
            output='screen'
        )
    ])

    return LaunchDescription([
        gazebo,
        fold_arm,
        odom_relay,
        cmd_vel_relay,
        nav2_slam,
        explore_lite,
        map_saver,
    ])

"""Task 2: find the robot's position on the saved map, then both stations, and drive to them."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            get_package_share_directory('tiago_exam'),
            '/launch/navigation.launch.py'
        ])
    )

    station_markers = TimerAction(period=25.0, actions=[
        Node(
            package='aruco_ros',
            executable='marker_publisher',
            name='marker_publisher',
            output='screen',
            parameters=[{
                'image_is_rectified': True,
                'marker_size': 0.25,
                'reference_frame': 'base_footprint',
                'camera_frame': 'head_front_camera_rgb_optical_frame',
                'use_sim_time': True,
            }],
            remappings=[
                ('/image', '/head_front_camera/rgb/image_raw'),
                ('/camera_info', '/head_front_camera/rgb/camera_info'),
                ('/marker_publisher/markers', '/aruco_station/markers'),
            ]
        )
    ])

    # The node first moves the robot to this pose, away from the place where the mapping
    # began, so that it has to localize itself.
    navigator = TimerAction(period=35.0, actions=[
        Node(
            package='tiago_exam',
            executable='task2_navigator.py',
            name='task2_navigator',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'test_teleport': True,
                'test_teleport_x': -1.7,
                'test_teleport_y': -3.5,
                'test_teleport_yaw': 0.0,
            }]
        )
    ])

    # Only to watch the camera image.
    image_view = TimerAction(period=35.0, actions=[
        ExecuteProcess(cmd=['ros2', 'run', 'rqt_image_view', 'rqt_image_view'], output='screen')
    ])

    return LaunchDescription([navigation, station_markers, navigator, image_view])

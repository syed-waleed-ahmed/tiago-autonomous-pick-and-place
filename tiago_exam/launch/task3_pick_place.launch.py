"""Task 3: carry both cubes from the pick station to the place station."""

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

    cube_markers = TimerAction(period=25.0, actions=[
        Node(
            package='aruco_ros',
            executable='marker_publisher',
            name='marker_publisher_cubes',
            output='screen',
            parameters=[{
                'image_is_rectified': True,
                'marker_size': 0.07,
                'reference_frame': 'base_footprint',
                'camera_frame': 'head_front_camera_rgb_optical_frame',
                'use_sim_time': True,
            }],
            remappings=[
                ('/image', '/head_front_camera/rgb/image_raw'),
                ('/camera_info', '/head_front_camera/rgb/camera_info'),
                ('/marker_publisher_cubes/markers', '/aruco_cubes/markers'),
            ]
        )
    ])

    # Only to watch the camera image.
    image_view = TimerAction(period=30.0, actions=[
        ExecuteProcess(cmd=['ros2', 'run', 'rqt_image_view', 'rqt_image_view'], output='screen')
    ])

    # Late, because the global localization needs a settled TF tree.
    pick_place = TimerAction(period=50.0, actions=[
        Node(
            package='tiago_exam',
            executable='task3_pick_place.py',
            name='pick_place_navigator',
            output='screen',
            parameters=[{'use_sim_time': True}]
        )
    ])

    return LaunchDescription([navigation, cube_markers, image_view, pick_place])

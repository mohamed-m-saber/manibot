import os
from launch.actions import IncludeLaunchDescription
from launch_ros.actions import Node
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch import LaunchDescription
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    manibot_drivers = get_package_share_directory('manibot_vision')
    manibot_bringup = get_package_share_directory('manibot_bringup')

    manibot_motion_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(manibot_bringup, 'launch', 'motion_mecanum.launch.py'))
    )

    fingertip_detector_node = Node(
        package='manibot_vision',
        executable='finger_tip_detector.py',
        name='fingertip_detector',
        output='screen',
        parameters=[{
            'label': 'finger',
            'max_num_hands': 1,
            'min_detection_confidence': 0.6,
            'min_tracking_confidence': 0.6,
            'publish_debug_image': False,
        }]
    )

    fingertip_tracker_node = Node(
        package='manibot_vision',
        executable='finger_tip_tracker.py',
        name='fingertip_tracker',
        output='screen',
        parameters=[{
            'default_target': 'finger',
        }],
        remappings=[
    ('cmd_vel', 'cmd_vel_nav')
]
    )

    return LaunchDescription(
        [
            manibot_motion_launch,
            fingertip_detector_node,
            fingertip_tracker_node,
        ]
    )

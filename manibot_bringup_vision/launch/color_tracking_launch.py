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
            os.path.join(manibot_bringup, 'launch', 'motion.launch.py'))
    )

    color_detector_node = Node(
        package='manibot_vision',
        executable='color_detector.py',
        name='color_detector',
        output='screen'
    )

    color_tracker_node = Node(
        package='manibot_vision',
        executable='color_tracker_node.py',
        name='color_tracker',
        output='screen'
    )


    return LaunchDescription(
        [
            manibot_motion_launch,
            color_detector_node,
            color_tracker_node,
        ]
    )

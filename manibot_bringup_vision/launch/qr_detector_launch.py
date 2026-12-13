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

    qr_detector_node = Node(
        package='manibot_vision',
        executable='qr_detector.py',
        name='qr_detector',
        output='screen'
    )

    qr_executor_node = Node(
        package='manibot_vision',
        executable='qr_executor.py',
        name='qr_executor',
        output='screen'
    )

 
    return LaunchDescription(
        [
            manibot_motion_launch,
            qr_detector_node,
            qr_executor_node
        ]
    )

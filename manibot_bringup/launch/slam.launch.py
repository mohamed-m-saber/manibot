import os
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch import LaunchDescription
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    
    manibot_bringup = get_package_share_directory('manibot_bringup')
    manibot_slam = get_package_share_directory('manibot_slam')

    manibot_bringup_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(manibot_bringup, 'launch', 'motion.launch.py'))
       )

    manibot_slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(manibot_slam, 'launch', 'online_sync_slam.launch.py'))
        )

    return LaunchDescription(
        [
            manibot_bringup_launch,
            manibot_slam_launch
        ]
    )

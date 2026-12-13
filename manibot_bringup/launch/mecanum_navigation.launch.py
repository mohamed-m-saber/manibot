import os
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch import LaunchDescription
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():

    manibot_drivers = get_package_share_directory('manibot_drivers')
    manibot_navigation = get_package_share_directory('manibot_navigation')
    manibot_lidar = get_package_share_directory('rplidar_ros')
    manibot_localization = get_package_share_directory('manibot_localization')
    manibot_description = get_package_share_directory('manibot_description')
    
    manibot_lidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(manibot_lidar, 'launch', 'rplidar_a1_launch.py'))
        )
    
    manibot_localization_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(manibot_localization, 'launch', 'manibot_localization.launch.py'))
        )
    
    manibot_drivers_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(manibot_drivers, 'launch', 'mecanum_drivers.launch.py'))
        )

    manibot_description_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(manibot_description, 'launch', 'manibot_description.launch.py'))
        )

    mecanum_navigation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(manibot_navigation, 'launch', 'mecanum_navigation.launch.py'))
        )

    return LaunchDescription(
        [
            manibot_lidar_launch,
            manibot_localization_launch,
            manibot_drivers_launch,
            mecanum_navigation_launch,
            manibot_description_launch
        ]
    )

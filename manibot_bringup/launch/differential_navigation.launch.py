import os
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch import LaunchDescription
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    
    manibot_bringup = get_package_share_directory('manibot_bringup')
    manibot_navigation = get_package_share_directory('manibot_navigation')
    
    manibot_bringup_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(manibot_bringup, 'launch', 'motion.launch.py'))
       )

    # map:=/full/path/name.yaml is passed on to manibot_navigation (default BUE.yaml)
    map_arg = DeclareLaunchArgument(
        'map', default_value=os.path.join(manibot_navigation, 'maps', 'BUE.yaml'))

    differential_navigation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(manibot_navigation, 'launch', 'differential_navigation.launch.py')),
        launch_arguments={'map': LaunchConfiguration('map')}.items()
        )
        
    return LaunchDescription(
        [
            map_arg,
            manibot_bringup_launch,
            differential_navigation_launch
        ]
    )

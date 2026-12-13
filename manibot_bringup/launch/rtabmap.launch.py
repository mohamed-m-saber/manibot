import os
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    manibot_bringup = get_package_share_directory('manibot_bringup')
    manibot_rtabmap = get_package_share_directory('manibot_rtabmap')

    # Declare mode argument at top level
    declare_mode = DeclareLaunchArgument(
        'mode',
        default_value='localization',
        description='RTAB-Map mode: "mapping" or "localization"'
    )
    mode = LaunchConfiguration('mode')

    manibot_bringup_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(manibot_bringup, 'launch', 'motion.launch.py'))
    )

    manibot_rtabmap_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(manibot_rtabmap, 'launch', 'rtabmap_launch.py')
        ),
        launch_arguments={
            'mode': mode
        }.items()
    )

    return LaunchDescription([
        declare_mode,
        manibot_bringup_launch,
        manibot_rtabmap_launch
    ])

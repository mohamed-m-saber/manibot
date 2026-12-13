import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

def generate_launch_description():
    # Paths
    rtabmap_launch_dir = get_package_share_directory('rtabmap_launch')
    
    # Default database path (same as original)
    default_db_path = os.path.expanduser('~/manibot_ws/src/manibot_rtabmap/maps/rtabmap.db')

    # Declare arguments
    declare_db_path = DeclareLaunchArgument(
        'database_path', default_value=default_db_path,
        description='Path to RTAB-Map database'
    )
    
    declare_mode = DeclareLaunchArgument(
        'mode', default_value='localization',
        description='RTAB-Map mode: "mapping" or "localization"'
    )
    
    mode = LaunchConfiguration('mode')
    
    # Determine boolean localization flag from mode string
    # In mapping mode: localization = false, in localization mode: localization = true
    localization_flag = PythonExpression([
        "'true' if '", mode, "' == 'localization' else 'false'"
    ])
    
    # map_always_update: true for mapping, false for localization
    map_always_update_flag = PythonExpression([
        "'true' if '", mode, "' == 'mapping' else 'false'"
    ])
    
    # Build rtabmap_args based on mode
    # Common grid generation arguments for both modes
    common_grid_args = '--Grid/Sensor true --Grid/RangeMax 4.0 --Grid/3D false'
    
    # Mapping: no special memory flag (default incremental is fine)
    # Localization: must set --Mem/IncrementalMemory false to load full map
    rtabmap_args_value = PythonExpression([
        "'", common_grid_args, "' if '", mode, "' == 'mapping' ",
        "else '--Mem/IncrementalMemory false --Mem/InitWMWithAllNodes true ",
        common_grid_args, "'"
    ])

    # RTAB-Map Launch (includes both mapping and localization modes)
    rtabmap_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(rtabmap_launch_dir, 'launch', 'rtabmap.launch.py')
        ),
        launch_arguments={
            # Fixed topic remappings and settings
            'rgb_topic': '/camera/color/image_raw',
            'depth_topic': '/camera/depth/image_raw',
            'camera_info_topic': '/camera/color/camera_info',
            'frame_id': 'base_link',
            'approx_sync': 'true',
            
            'namespace':'',
            'visual_odometry': 'false',
            'odom_topic': '/odometry/filtered',
            'rtabmap_viz': 'true',
            
            # Database path (passed as argument)
            'database_path': LaunchConfiguration('database_path'),
            
            # Mode-dependent parameters
            'localization': localization_flag,
            'publish_map': 'true',                 # Always publish map for Nav2/RViz
            'map_always_update': map_always_update_flag,
            'map_frame_id': 'map',                  # Explicit map frame
            'publish_tf': 'true',                   # Broadcast map->odom transform
            'grid_map_topic': '/map',               # Standard topic for Nav2
            
            # RTAB-Map internal arguments (no --delete_db_on_start)
            'rtabmap_args': rtabmap_args_value,
            
            # Depth filter parameters (unchanged)
            'param_min_depth': '0.3',
            'param_max_depth': '4.0',
        }.items()
    )

    # Relay initial pose from RViz to RTAB-Map (works for both modes)
#    initialpose_relay = Node(
#        package='topic_tools',
#        executable='relay',
#        name='initialpose_relay',
#        arguments=['/initialpose', '/rtabmap/set_pose']
#    )

    return LaunchDescription([
        declare_db_path,
        declare_mode,
        rtabmap_node,
  #      initialpose_relay
    ])

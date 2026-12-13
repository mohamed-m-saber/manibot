# manibot_bringup

A ROS 2 (`ament_cmake`) package with the top-level launch files for the Manibot mobile robot. It has no nodes or source code of its own. Each launch file includes launch files from other Manibot packages to start the whole robot stack in one command. The build only installs the `launch/` directory into `share/manibot_bringup`.

- **Maintainer:** nermeen (nermeen.abdalaleem@gmail.com)
- **Version:** 0.0.0
- **Build type:** ament_cmake

## Package layout

```
manibot_bringup/
├── CMakeLists.txt        # installs launch/
├── package.xml
└── launch/
    ├── motion.launch.py
    ├── motion_mecanum.launch.py
    ├── slam.launch.py
    ├── rtabmap.launch.py
    ├── differential_navigation.launch.py
    └── mecanum_navigation.launch.py
```

## Launch files

### Base bringup (hardware + state)

| Launch file | Drive type | Includes |
|---|---|---|
| `motion.launch.py` | Differential | `manibot_drivers/differential_drivers.launch.py`, `rplidar_ros/rplidar_a1_launch.py`, `manibot_localization/manibot_localization.launch.py`, `manibot_description/manibot_description.launch.py` |
| `motion_mecanum.launch.py` | Mecanum | Same as above, but uses `manibot_drivers/mecanum_drivers.launch.py` |

Both start the motor drivers, the RPLIDAR A1, localization (odometry/EKF) and the robot description (URDF / robot_state_publisher).

### Applications

| Launch file | Builds on | Adds | Arguments |
|---|---|---|---|
| `slam.launch.py` | `motion.launch.py` | `manibot_slam/online_sync_slam.launch.py` (slam_toolbox, online sync) | none |
| `rtabmap.launch.py` | `motion.launch.py` | `manibot_rtabmap/rtabmap_launch.py` | `mode`: `mapping` or `localization` (default `localization`) |
| `differential_navigation.launch.py` | `motion.launch.py` | `manibot_navigation/differential_navigation.launch.py` (Nav2) | none |
| `mecanum_navigation.launch.py` | Its own includes: lidar, localization, mecanum drivers, description | `manibot_navigation/mecanum_navigation.launch.py` (Nav2) | none |

## Usage

```bash
# Hardware only
ros2 launch manibot_bringup motion.launch.py          # differential
ros2 launch manibot_bringup motion_mecanum.launch.py  # mecanum

# Mapping
ros2 launch manibot_bringup slam.launch.py
ros2 launch manibot_bringup rtabmap.launch.py mode:=mapping

# Navigation
ros2 launch manibot_bringup differential_navigation.launch.py
ros2 launch manibot_bringup mecanum_navigation.launch.py
ros2 launch manibot_bringup rtabmap.launch.py mode:=localization
```

## Dependencies

These are needed at runtime but are **not declared** in `package.xml`:

- `manibot_drivers`
- `manibot_description`
- `manibot_localization`
- `manibot_navigation`
- `manibot_slam`
- `manibot_rtabmap`
- `rplidar_ros`

## Notes / possible cleanup

- `package.xml` still has the placeholder description and license (`TODO`). It should also list the packages above as `<exec_depend>`.
- `mecanum_navigation.launch.py` repeats the contents of `motion_mecanum.launch.py` instead of including it, unlike the differential version. It could include `motion_mecanum.launch.py` instead.
- `slam.launch.py` and `rtabmap.launch.py` always use the **differential** base (`motion.launch.py`). There is no mecanum version.
- `CMakeLists.txt` calls `find_package(ament_cmake REQUIRED)` twice.
- `launch/.differential_navigation.launch.py.swp` is a leftover Vim swap file. It gets installed with the launch directory and should be deleted.

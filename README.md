# Manibot — ROS 2 autonomous mobile manipulator (mobile base)

ROS 2 Jazzy workspace for the Manibot mobile base, which runs on an NVIDIA Jetson. It maps a room with a
2-D lidar, localizes and navigates autonomously between named waypoints with Nav2, and has a
vision and voice stack for interacting with people. The arm that rides on top lives in
[manibot-arm](https://github.com/mohamed-m-saber/manibot-arm).

<p>
  <img src="docs/manibot.jpg" width="32%" alt="Manibot mobile manipulator">
  <img src="docs/slam.jpg" width="33%" alt="Lidar SLAM: the robot maps the arena (map in the corner)">
  <img src="docs/navigation.jpg" width="33%" alt="Autonomous navigation with Nav2">
</p>

▶️ **Video:** [ManiBot Orin: autonomous manipulation and navigation platform](https://www.youtube.com/watch?v=CCtYUMaw_nc)
· [Product page](https://robox-industries.com/products/manibot-orin)

## Packages

| Package | What it does |
|---|---|
| `manibot_bringup` | Top-level launch files: hardware, SLAM, RTAB-Map, navigation (differential and mecanum). Scripts for the laptop/robot workflow and for saving waypoints. |
| `manibot_drivers` | Motor and encoder nodes, PID speed control (differential and mecanum), IMU, Arduino serial bridge, joystick and keyboard teleop, waypoint navigation. |
| `manibot_description` | URDF and meshes, `robot_state_publisher`. |
| `manibot_localization` | EKF fusing wheel odometry and IMU (`robot_localization`). |
| `manibot_slam` | slam_toolbox online mapping. |
| `manibot_rtabmap` | RTAB-Map visual mapping and localization with the Orbbec Astra depth camera. |
| `manibot_navigation` | Nav2 + AMCL configuration for differential and mecanum drive. |
| `manibot_vision` | Colour tracking, face detection and recognition (YuNet + SFace), YOLOv8 person detection, hand-gesture recognition, semantic segmentation (SegFormer / CLIP), and voice commands with offline text-to-speech (Piper). |
| `manibot_visualization` | RViz configurations for mapping and navigation. |
| `cube_msgs` | Messages and actions shared with the arm. |

## Laptop ↔ robot workflow

SLAM and navigation run on the robot. RViz, teleop and waypoint saving run on a laptop on the same
network (CycloneDDS). One laptop command drives the robot side over SSH:

```bash
manibot map              # build a new map with slam_toolbox, drive with the keyboard
manibot waypoints [MAP]  # localize on a map and save named waypoints from RViz
manibot run [MAP]        # navigate through the saved waypoints
manibot status | stop
```

## Tech

ROS 2 Jazzy · Nav2 · AMCL · slam_toolbox · RTAB-Map · robot_localization · RPLIDAR A1 ·
Orbbec Astra · NVIDIA Jetson · Python · C++ · OpenCV · YOLOv8 · CycloneDDS

## Build

```bash
cd ~/manibot_ws/src
git clone https://github.com/Slamtec/rplidar_ros.git
git clone https://github.com/orbbec/ros2_astra_camera.git
cd .. && colcon build --symlink-install && source install/setup.bash
ros2 launch manibot_bringup differential_navigation.launch.py
```

Model weights (`*.onnx`, `*.engine`, `*.pt`) are not in the repository. See
`manibot_vision/scripts/download_face_models.sh`.

A team project.

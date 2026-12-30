# OrctoBot - Ros2 based Autonomous Mobile Robot

![Ubuntu](https://img.shields.io/badge/Ubuntu-22.04-E95420?style=flat&logo=ubuntu&logoColor=white)
![ROS 2](https://img.shields.io/badge/ROS_2-Humble-22314E?style=flat&logo=ros&logoColor=white)
![License](https://img.shields.io/badge/License-MIT-green?style=flat)

<p align="center">
  <img src="doc/images/AMR_V2.jpg" height="300" width="45%">
  <img src="doc/images/AMR_V2_render.png" height="300" width="45%">
</p>

## Overview
This repository contains the core ROS 2 Humble software stack for a custom differential-drive Autonomous Mobile Robot. It integrates custom low-level motor drivers, IMU sensor fusion, and system bringup launch files to enable real-time control, mapping, and autonomous navigation with Nav2.

## Features
OrctoBot feature different submodules to achieve autonomous driving. 
- **System Bringup (`robot_bringup`):** Unified launch configurations for hardware nodes, robot state publisher, sensor pipelines, and RViz visualization.
- **Motor Driver Interface (`motor_driver`):** C++/Python nodes handling differential-drive velocity commands, encoder feedback processing, and serial/CAN motor control.
- **IMU & Sensor Drivers (`mpu_driver`):** Hardware driver parsing 6-DOF IMU acceleration/gyroscope data and publishing standard ROS 2 `sensor_msgs/msg/Imu` messages.
- **Autonomous Navigation:** Configured to work seamlessly with Nav2 for slam_toolbox mapping, costmaps, and waypoint trajectory planning.
- **Object Finder:**  Detects object with depth camera, measures the distance and marks them on the map in RViz.

## Demo

<!-- https://github.com/user-attachments/assets/ac434ef6-ad84-4918-a999-56cd4069c29d

Room Mapping with SlamToolbox and controlled with Xbox controller


https://github.com/user-attachments/assets/2d8389c9-a3b0-48fe-ae20-977aa08076a4

Robot Localization with AMCL and auto navigation with Nav2 -->

<table>
  <tr>
    <td align="center">
      <video src="https://github.com/user-attachments/assets/ac434ef6-ad84-4918-a999-56cd4069c29d" width="100%" controls></video>
      <b>Room Mapping with SLAM Toolbox controlled with Xbox Controller</b>
    </td>
    <td align="center">
      <video src="https://github.com/user-attachments/assets/2d8389c9-a3b0-48fe-ae20-977aa08076a4" width="100%" controls></video>
      <b>Robot Localization with AMCL and autonomous navigation with Nav2</b>
    </td>
  </tr>
</table>

## Hardware Specification
| Component | Specification | Details / Interfaces |
| :--- | :--- | :--- |
| **Single Board Computer** | Raspberry Pi 4 Model B (4GB RAM) | Runs Ubuntu 22.04 LTS & ROS 2 Humble. Handles high-level TF, Nav2, SLAM, and communication. |
| **LiDAR Sensor** | Slamtec RPLIDAR A1 (A1M8) | 2D 360° Laser Scanner (12m range, 5.5–10 Hz scan rate). |
| **Low-Level Controller** | Arduino Uno (ATmega328P) | Real-time hardware interface. Handles motor PWM control, quadrature encoder interrupts, and serial communication. |
| **Motor Driver** | TB6612FNG | Dual DC motor driver board interfaced via GPIO. |
| **Actuators** | WHEELTEC MG370 motor with GMR encoder | Differential drive motors with giant magnetoresistive encoders for wheel odometry feedback. |
| **IMU Sensor** | MPU6050 | 6-DOF IMU connected for fused odometry. |
| **Power Supply** | 3S Li-ion USB Battery  | 12V/5V dual voltage output for logic (5V/3A to Pi & Arduino) and high-current motor supply. |
| **Depth Camera**| Orbbec Gemini 335 | RGB-D camera connected over USB. Color and depth at 640x480, 15 fps, for object finding.|



## Prerequisites

- Ros2 Humble installed 
- `nav2`, `slam_toolbox` for exploration and mapping demos
- Hardware drivers for Orbbec and RPLIDAR if using physical sensors


## Installation

From Source:

```bash
# Go to your workspace and clone the package
cd ~/ros2_ws/src
git clone 

# Install missing dependencies
rosdep install --from-paths src --ignore-src -r -y

# Build 
colcon build --symlink-install
source install/setup.bash
```

## Usage
```bash
# Source the workspace
cd ~/OrctoBot_ws/src
source install/setup.bash

# Launch the following command in order
# Launch the base file (all hardware driver, joint publisher, ros2 control, joystick)
sudo -E bash -c "source /opt/ros/humble/setup.bash && source ~/Desktop/Ros2_ws/install/setup.bash && ros2 launch robot_bringup bringup.launch.py"

# Launch slam toolbox
sudo -E bash -c "source /opt/ros/humble/setup.bash && source ~/Desktop/Ros2_ws/install/setup.bash && ros2 launch slam_toolbox online_async_launch.py slam_params_file:=./src/robot_bringup/config/default_mapper_params_online_async.yaml use_sim_time:=false"

# Launch Nav2 stack with map
ros2 launch nav2_bringup bringup_launch.py params_file:=./src/robot_bringup/config/nav2_params.yaml use_sim_time:=false map:=./src/robot_bringup/maps/trial_map_2.yaml
```

Object Finding
```bash
# Launch the camera; depth must be aligned to the color image
ros2 launch robot_bringup camera.launch.py depth_registration:=true

# Launch the object finder (looks for shoes)
ros2 launch object_finder object_finder.launch.py

# Or other objects supported by COCO model
ros2 launch object_finder object_finder.launch.py model:=coco targets:="chair,bottle"
```


Remote Monitoring
```bash
# In the remote computer connected in the same network
# Run native Rviz with empty configuration
ros2 run rviz2 rviz2

# See what the object finder detects
ros2 run rqt_image_view rqt_image_view /object_finder/image/compressed
```


## Troubles that I ran into
- Remote Monitoring in WSL2
  - I used WSL2 with 22.04 Ubuntu, After included the "export ROS_DOMAIN_ID=0" in both machines bashrc file. Need to ensure the wsl2 support UDP broadcasting. It can be checked with 
  ```bash
  # Check Active UDP Sockets in WSL2
  ss -ulnp 

  # If no sockets found, update wsl 
  wsl --update

  # To test UDP boardcasting, open two terminal and type commands separately
  # Terminal 1
  nc -ul -p 9999
  # Terminal 2
  echo "hello udp" | nc -u -w1 127.0.0.1 9999
   
  # Terminal 1 should respond with hello udp 
  ```


- Why need sudo to launch the robot
  - I am using GPIO library to control the motor which require root access 


- Raspberry pi 4 does not have enough bandwidth for remote monitoring when Slam toolbox and Nav2 are running together
  - I just use a long ethernet cable for testing
  - Might be worth buying a separate internet USB


## To do list
- [x] Complete base project setup
- [x] Add PID control to motor firmware
- [] Add object finding with camera
<!-- - [] Test remote control with [Nav2_GUI](https://github.com/victorho921/Custom-ROS2-AGV-GUI) -->



## License

This workspace uses MIT-style licenses for its packages. See each package for exact license details.
The shoe detection model in object_finder is based on Ultralytics YOLOv8 and is licensed under AGPL-3.0.

## Author

Built by [Victor Yeung](https://github.com/victorho921), a robot enthusiast who tries to make a little progress after a long day of work. 

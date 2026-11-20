# Wall-Clearing Mobile Manipulator

Technical project for the **Robotics Lab 2026** course (Prof. Mario Selvaggio, University of Naples Federico II).

Author: Paolo Iaccarino

## Quick start

From a clean clone to the running simulation. The commands assume the repository is cloned in your home directory and that the host has an NVIDIA GPU with `nvidia-container-toolkit` (see [Requirements](#requirements) otherwise).

On the host:

```bash
cd ~
git clone https://github.com/iaccapaolo/Progetto-ROBOTICS-LAB.git
cd Progetto-ROBOTICS-LAB/docker_scripts
chmod +x *.sh
./docker_build_image.sh rl_project_img
./docker_run_container.sh rl_project_img rl_project_cont Progetto-ROBOTICS-LAB/src
```

Inside the container:

```bash
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch husky_ur_description gazebo.launch.py
```

In a second terminal on the host, attach to the container and drive the robot with the keyboard:

```bash
cd ~/Progetto-ROBOTICS-LAB/docker_scripts
./docker_connect.sh rl_project_cont
```

```bash
source ~/ros2_ws/install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/platform/cmd_vel_unstamped
```

## Overview

A mobile manipulator (Clearpath Husky with a Universal Robots UR5e arm) must reach a goal along a path where some passages are blocked by light walls. When navigation finds the path blocked, the mobile base aligns with the wall and asks the arm, through ROS 2 actions, to remove it. The arm localizes the wall with a wrist camera, grasps it with a Gazebo detachable joint and moves it out of the way; the base then resumes navigation.

The mobile base and the arm are treated as two cooperating robots, with separate controllers, sensors and topics (`/platform/...` for the base, `/arm/...` for the arm), and they depend on each other to complete the mission. Since they form a single model in Gazebo, they share one `controller_manager`, loaded by the `ign_ros2_control` plugin.

**Status:** Phase 0 (environment) and phase 1a (Husky base in Gazebo, driven through `ros2_control`) completed.

## Repository structure

```text
Progetto-ROBOTICS-LAB/
├── docker_scripts/              # Dockerfile and scripts to build and run the container
└── src/                         # ROS 2 packages (mounted into the container workspace)
    └── husky_ur_description/    # robot description, controllers and Gazebo launch
        ├── config/controllers.yaml
        ├── launch/gazebo.launch.py
        └── urdf/husky_ur.urdf.xacro
```

## Requirements

- Linux host with Docker
- NVIDIA GPU with [`nvidia-container-toolkit`](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html), for hardware-accelerated Gazebo rendering

The container provides Ubuntu 22.04, ROS 2 Humble and Gazebo Fortress.

**Without an NVIDIA GPU:** `docker_run_container.sh` starts the container with `--gpus all`, which fails if `nvidia-container-toolkit` is not installed. Remove `--gpus all` and the three NVIDIA `--env` options from the `docker run` line of the script; Gazebo then uses software rendering.

## Setup in detail

### 1. Build the image

```bash
cd docker_scripts
chmod +x *.sh
./docker_build_image.sh rl_project_img
```

### 2. Run the container

The third argument is the path of the repository's `src/` folder **relative to your home directory**; it is mounted as `/home/user/ros2_ws/src` inside the container.

```bash
./docker_run_container.sh rl_project_img rl_project_cont <path-from-home>/Progetto-ROBOTICS-LAB/src
```

The container is removed on exit (`--rm`); the source code in `src/` stays on the host.

### 3. Open more terminals in the same container

```bash
./docker_connect.sh rl_project_cont
```

In each new terminal, source the workspace with `source ~/ros2_ws/install/setup.bash`.

### 4. Check the environment

Inside the container:

```bash
ros2 pkg list | grep -E 'clearpath_gz|ur_description|aruco_ros|nav2_bringup|slam_toolbox|ign_ros2_control'
```

All six packages must be listed.

## Running the simulation

### Launch

```bash
ros2 launch husky_ur_description gazebo.launch.py
```

The launch file starts Gazebo Fortress with an empty world, publishes the robot description, spawns the robot, bridges the simulated clock to ROS and, once the robot is spawned, starts the controllers.

### Expected result

- The Husky appears in Gazebo.
- `ros2 control list_controllers` lists `joint_state_broadcaster` and `platform_velocity_controller` as **active**.
- The robot moves with `teleop_twist_keyboard` on `/platform/cmd_vel_unstamped`.
- `ros2 run tf2_ros tf2_echo odom base_link` shows the pose changing while the robot moves.

### Main topics

| Topic | Type | Description |
| --- | --- | --- |
| `/platform/cmd_vel_unstamped` | `geometry_msgs/msg/Twist` | velocity command for the base |
| `/platform/odom` | `nav_msgs/msg/Odometry` | wheel odometry |
| `/platform/joint_states` | `sensor_msgs/msg/JointState` | joint states, read by `robot_state_publisher` |
| `/tf` | `tf2_msgs/msg/TFMessage` | includes `odom → base_link` from the wheel controller |
| `/clock` | `rosgraph_msgs/msg/Clock` | simulated time from Gazebo |

### Design notes

- **Base model:** the Husky is the `a200` macro from Clearpath's `clearpath_platform_description`, used unchanged. Our Xacro declares the macro's arguments before including it (simulation mode, empty namespace, our controllers file), so our defaults take precedence.
- **Base controller:** `diff_drive_controller`, since the two wheels on each side receive the same command (skid steer). Wheel separation, radius and the `1.875` separation multiplier come from Clearpath's configuration. Unlike Clearpath, `enable_odom_tf` is `true`, because Nav2 needs the `odom → base_link` transform and no EKF is used.
- **Mesh resolution:** Clearpath meshes use `package://` URIs, so the launch file adds every package's `share/` folder to `IGN_GAZEBO_RESOURCE_PATH`, as `clearpath_gz` does.

## Roadmap

- [x] Phase 0 — Development environment (Docker, Gazebo Fortress, dependencies)
- [ ] Phase 1 — Robot model
  - [x] 1a — Husky base in Gazebo, driven through `ros2_control`
  - [ ] 1b — UR5e arm mounted on the base, with its controllers
  - [ ] 1c — Sensors: front 2D lidar, wrist RGB-D camera
- [ ] Phase 2 — Arm alone: KDL Cartesian trajectory with effort control, detachable-joint grasp
- [ ] Phase 3 — Arm vision: wall pose from ArUco marker
- [ ] Phase 4 — Base: world, map, Nav2, laser-based alignment
- [ ] Phase 5 — Integration: actions, mission coordinator, single configurable launch
- [ ] Phase 6 — Extensions: multiple walls, transport to a deposit area, markerless detection

## Credits

- The Docker scripts in `docker_scripts/` come from the course repository [RoboticsLab2026/ros2_docker_scripts](https://github.com/RoboticsLab2026/ros2_docker_scripts). Changes made for this project:
  - **`Dockerfile`:** added a separate block with the project dependencies (Clearpath Husky description and simulator, UR description, KDL, Nav2, slam_toolbox, aruco_ros, image tools, keyboard teleop). The original blocks are unchanged.
  - **`docker_run_container.sh`:** added `--gpus all` and the NVIDIA environment variables to the `docker run` command, to render Gazebo on the NVIDIA GPU of a hybrid-graphics laptop (PRIME offload).
- The launch file follows the structure of `iiwa.launch.py` in the course package [RoboticsLab2026/ros2_sensors_and_actuators](https://github.com/RoboticsLab2026/ros2_sensors_and_actuators).
- The Husky model and its controller parameters come from Clearpath Robotics' `clearpath_platform_description` and `clearpath_control` packages.

## Use of AI tools

This project was developed with the help of Claude (Anthropic) as an assistant, used for searching packages and reference repositories, reading the suggested papers, discussing the system architecture, and drafting configuration and documentation. All code was written, tested and reviewed by the author.

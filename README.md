# Wall-Clearing Mobile Manipulator

Technical project for the **Robotics Lab 2026** course (Prof. Mario Selvaggio, University of Naples Federico II).

Author: Paolo Iaccarino

## Quick start

From a clean clone to the running simulation. The repository must be inside your home directory, and the host needs an NVIDIA GPU with `nvidia-container-toolkit` (see [Requirements](#requirements) otherwise).

On the host:

```bash
cd ~
git clone https://github.com/iaccapaolo/Progetto-ROBOTICS-LAB.git
cd Progetto-ROBOTICS-LAB
chmod +x start.sh connect.sh docker_scripts/*.sh
./start.sh
```

`start.sh` builds the Docker image the first time, starts the container with the repository's `src/` folder mounted as the ROS 2 workspace, builds the workspace and opens a shell with the environment already sourced. In that shell:

```bash
ros2 launch husky_ur_description gazebo.launch.py
```

To open another terminal in the same container, from the repository folder on the host:

```bash
./connect.sh
```

In that terminal, drive the base with the keyboard:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/platform/cmd_vel_unstamped
```

or move the arm (rotates the base joint and the wrist by 1 rad in 3 s):

```bash
ros2 topic pub --once /arm_trajectory_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory "{joint_names: [arm_shoulder_pan_joint, arm_shoulder_lift_joint, arm_elbow_joint, arm_wrist_1_joint, arm_wrist_2_joint, arm_wrist_3_joint], points: [{positions: [1.0, -1.57, 0.0, -1.57, 1.0, 0.0], time_from_start: {sec: 3}}]}"
```

## Overview

A mobile manipulator (Clearpath Husky with a Universal Robots UR5e arm) must reach a goal along a path where some passages are blocked by light walls. When navigation finds the path blocked, the mobile base aligns with the wall and asks the arm, through ROS 2 actions, to remove it. The arm localizes the wall with a wrist camera, grasps it with a Gazebo detachable joint and moves it out of the way; the base then resumes navigation.

The mobile base and the arm are treated as two cooperating robots, with separate controllers, sensors and topics, and they depend on each other to complete the mission. Since they form a single model in Gazebo, they share one `controller_manager`, loaded by the `ign_ros2_control` plugin: base topics are under `/platform/...`, arm controllers are named `arm_*`.

**Status:** Phase 0 (environment) and phase 1 (robot model: Husky base, UR5e arm, sensors) completed.

## Repository structure

```text
Progetto-ROBOTICS-LAB/
├── start.sh                     # builds the image if needed, starts the container and builds the workspace
├── connect.sh                   # opens another terminal in the running container
├── docker_scripts/              # Dockerfile and course scripts to build and run the container
└── src/                         # ROS 2 packages (mounted into the container workspace)
    └── husky_ur_description/    # robot description, controllers and Gazebo launch
        ├── config/controllers.yaml
        ├── launch/gazebo.launch.py
        └── urdf/
            ├── husky_ur.urdf.xacro       # Husky base + UR5e arm + sensors
            ├── arm.ros2_control.xacro    # ros2_control interfaces of the arm
            └── sensors.urdf.xacro        # front lidar, wrist RGB-D camera, Gazebo Sensors system
```

## Requirements

- Linux host with Docker
- NVIDIA GPU with [`nvidia-container-toolkit`](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html), for hardware-accelerated Gazebo rendering

The container provides Ubuntu 22.04, ROS 2 Humble and Gazebo Fortress.

**Without an NVIDIA GPU:** `docker_run_container.sh` starts the container with `--gpus all`, which fails if `nvidia-container-toolkit` is not installed. Remove `--gpus all` and the three NVIDIA `--env` options from the `docker run` line of the script; Gazebo then uses software rendering.

## Setup in detail

`start.sh` and `connect.sh` wrap the course scripts in `docker_scripts/`. The steps they perform are:

1. **Build the image** (only if `rl_project_img` does not exist yet), from inside `docker_scripts/`:

   ```bash
   ./docker_build_image.sh rl_project_img
   ```

2. **Run the container.** The third argument is the path of the repository's `src/` folder relative to the home directory, mounted as `/home/user/ros2_ws/src`. Any further argument is the command run inside the container: `start.sh` passes the workspace build followed by an interactive shell.

   ```bash
   ./docker_run_container.sh rl_project_img rl_project_cont Progetto-ROBOTICS-LAB/src \
     bash -c "source /opt/ros/humble/setup.bash && cd ~/ros2_ws && colcon build --symlink-install; exec bash"
   ```

   The container is removed on exit (`--rm`): the source code in `src/` stays on the host, while `build/` and `install/` are rebuilt at every start.

3. **Attach more terminals:**

   ```bash
   ./docker_connect.sh rl_project_cont
   ```

   New terminals source the workspace automatically, through the `.bashrc` set up by the Dockerfile.

To rebuild after changing the code, without restarting the container:

```bash
cd ~/ros2_ws && colcon build --symlink-install && source install/setup.bash
```

## Running the simulation

### Launch

```bash
ros2 launch husky_ur_description gazebo.launch.py
```

The launch file starts Gazebo Fortress with an empty world, publishes the robot description, spawns the robot, bridges the simulated clock and the sensor data to ROS and, once the robot is spawned, starts the controllers.

### Expected result

- The Husky appears in Gazebo with the UR5e on the front part of its top plate, pointing upwards and still.
- `ros2 control list_controllers` lists `joint_state_broadcaster`, `platform_velocity_controller` and `arm_trajectory_controller` as **active**.
- The base moves with `teleop_twist_keyboard` on `/platform/cmd_vel_unstamped`, also with the arm mounted.
- The arm follows a trajectory published on `/arm_trajectory_controller/joint_trajectory`.
- `ros2 run tf2_ros tf2_echo odom base_link` shows the pose changing while the base moves.
- `/platform/scan` is published at about 10 Hz with frame `lidar_link`; an object placed in front of the base appears in the scan at the expected distance (a 1 m box with its front face 1.67 m from the base centre is measured at 1.14 m, the lidar being 0.53 m ahead of the centre).
- `/arm/camera/image` is published at about 15 Hz with frame `arm_camera_optical_frame`, and the view follows the wrist. With the joint positions `[1.59, -0.52, -1.80, -2.39, 2.94, 0.0]` the camera looks forward and slightly down, at an object in front of the base:

  ```bash
  ros2 run rqt_image_view rqt_image_view /arm/camera/image
  ```

### Main topics

| Topic | Type | Description |
| --- | --- | --- |
| `/platform/cmd_vel_unstamped` | `geometry_msgs/msg/Twist` | velocity command for the base |
| `/platform/odom` | `nav_msgs/msg/Odometry` | wheel odometry |
| `/platform/joint_states` | `sensor_msgs/msg/JointState` | states of all joints (wheels and arm), read by `robot_state_publisher` |
| `/arm_trajectory_controller/joint_trajectory` | `trajectory_msgs/msg/JointTrajectory` | joint trajectory command for the arm |
| `/platform/scan` | `sensor_msgs/msg/LaserScan` | front 2D lidar, 180° field of view |
| `/arm/camera/image` | `sensor_msgs/msg/Image` | wrist camera, colour image |
| `/arm/camera/depth_image` | `sensor_msgs/msg/Image` | wrist camera, depth image |
| `/arm/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | wrist camera, intrinsic parameters |
| `/tf` | `tf2_msgs/msg/TFMessage` | includes `odom → base_link` from the wheel controller |
| `/clock` | `rosgraph_msgs/msg/Clock` | simulated time from Gazebo |

### Design notes

- **Base model:** the Husky is the `a200` macro from Clearpath's `clearpath_platform_description`, used unchanged. Our Xacro declares the macro's arguments before including it (simulation mode, empty namespace, our controllers file), so our defaults take precedence.
- **Base controller:** `diff_drive_controller`, since the two wheels on each side receive the same command (skid steer). Wheel separation, radius and the `1.875` separation multiplier come from Clearpath's configuration. Unlike Clearpath, `enable_odom_tf` is `true`, because Nav2 needs the `odom → base_link` transform and no EKF is used.
- **Arm model:** the UR5e is the `ur_robot` macro from `ur_description`, mounted on Clearpath's `default_mount` frame (top plate), 25 cm forward of the base centre. All arm links and joints use the `arm_` prefix, because both the Husky and the UR define a `base_link`.
- **Arm interfaces:** the `ros2_control` block of the arm is written in this package instead of being generated by the UR macro, whose Ignition version only declares position and velocity command interfaces. Each joint currently declares only the `position` command interface. With `ign_ros2_control` on Humble, declaring also an `effort` command interface puts the joint in effort mode as soon as it is spawned, with zero torque: the arm falls before the controllers start and does not follow position commands afterwards. Effort control is introduced in phase 2 as the only command interface.
- **One controller manager:** `ign_ros2_control` is loaded once per Gazebo model and reads every `ros2_control` block of the URDF (the base one from Clearpath and the arm one from this package), so base and arm controllers share one `controller_manager` and one YAML file.
- **Sensors system:** the empty world of Gazebo Fortress does not load the `Sensors` system, which renders lidars and cameras, so the robot description loads it, as in the course iiwa example.
- **Front lidar:** a `gpu_lidar` mounted 12 cm ahead of Clearpath's `front_bumper_mount`, in front of the chassis and the wheels, with a 180° field of view, since the rear half would be blocked by the robot itself. Its scan plane is about 0.22 m above the ground, so the walls must be taller than that.
- **Wrist camera:** an `rgbd_camera` on `arm_tool0`, rotated so that its viewing direction (the camera x axis in Gazebo) coincides with the approach direction of the tool (the z axis of `arm_tool0`). The images are stamped with an optical frame (z forward, x right, y down), the ROS convention expected by `aruco_ros`. Field of view and resolution are those of the colour camera of an Intel RealSense D435.
- **Sensor frames:** `ignition_frame_id` sets the frame of the sensor messages to the URDF link, instead of Gazebo's scoped name, which does not exist in the ROS TF tree.
- **Mesh resolution:** Clearpath and UR meshes use `package://` URIs, so the launch file adds every package's `share/` folder to `IGN_GAZEBO_RESOURCE_PATH`, as `clearpath_gz` does.

## Roadmap

- [x] Phase 0 — Development environment (Docker, Gazebo Fortress, dependencies)
- [x] Phase 1 — Robot model
  - [x] 1a — Husky base in Gazebo, driven through `ros2_control`
  - [x] 1b — UR5e arm mounted on the base, with a joint trajectory controller
  - [x] 1c — Sensors: front 2D lidar, wrist RGB-D camera
- [ ] Phase 2 — Arm alone: KDL Cartesian trajectory with effort control, detachable-joint grasp
- [ ] Phase 3 — Arm vision: wall pose from ArUco marker
- [ ] Phase 4 — Base: world, map, Nav2, laser-based alignment
- [ ] Phase 5 — Integration: actions, mission coordinator, single configurable launch
- [ ] Phase 6 — Extensions: multiple walls, transport to a deposit area, markerless detection

## Changes by phase

Files created (**new**) and modified (**mod.**) in each phase. Paths starting with `urdf/`, `config/`, `launch/` or `package.xml` are inside `src/husky_ur_description/`.

### Phase 0 — Development environment

- **new** `docker_scripts/Dockerfile`: course Dockerfile; added the project dependencies
- **new** `docker_scripts/docker_build_image.sh`, `docker_connect.sh`: course scripts, unchanged
- **new** `docker_scripts/docker_run_container.sh`: course script; added GPU support

### Phase 1a — Husky base

- **new** `src/husky_ur_description/package.xml`, `CMakeLists.txt`: package with its dependencies
- **new** `urdf/husky_ur.urdf.xacro`: Husky base from Clearpath
- **new** `config/controllers.yaml`: joint state broadcaster and base velocity controller
- **new** `launch/gazebo.launch.py`: Gazebo, robot spawn, clock bridge, controllers
- **mod.** `README.md`: quick start

### Phase 1b — UR5e arm

- **new** `urdf/arm.ros2_control.xacro`: arm joint interfaces (position command)
- **mod.** `urdf/husky_ur.urdf.xacro`: added the UR5e arm on the base
- **mod.** `config/controllers.yaml`: added the arm trajectory controller
- **mod.** `launch/gazebo.launch.py`: added the arm controller spawner
- **mod.** `package.xml`: added the arm dependencies
- **new** `start.sh`, `connect.sh`: scripts to start and attach to the container
- **mod.** `docker_scripts/docker_run_container.sh`: command to run in the container as extra argument
- **mod.** `README.md`: arm section, startup scripts

### Phase 1c — Sensors

- **new** `urdf/sensors.urdf.xacro`: front lidar, wrist RGB-D camera, Gazebo Sensors system
- **mod.** `urdf/husky_ur.urdf.xacro`: added the sensors to the robot
- **mod.** `launch/gazebo.launch.py`: added the sensor bridge
- **mod.** `README.md`: sensor topics, expected results, design notes

## Credits

- The Docker scripts in `docker_scripts/` come from the course repository [RoboticsLab2026/ros2_docker_scripts](https://github.com/RoboticsLab2026/ros2_docker_scripts). Changes made for this project:
  - **`Dockerfile`:** added a separate block with the project dependencies (Clearpath Husky description and simulator, UR description, KDL, Nav2, slam_toolbox, aruco_ros, image tools, keyboard teleop). The original blocks are unchanged.
  - **`docker_run_container.sh`:** added `--gpus all` and the NVIDIA environment variables to the `docker run` command, to render Gazebo on the NVIDIA GPU of a hybrid-graphics laptop (PRIME offload); arguments after the third one are passed to `docker run` as the command to execute in the container (`"${@:4}"`), which `start.sh` uses to build the workspace at startup. With three arguments the script behaves as the original.
  - `start.sh` and `connect.sh` are new wrappers around the course scripts; `start.sh` computes the path of `src/` relative to the home directory, as `docker_run_container.sh` expects.
- The launch file follows the structure of `iiwa.launch.py` in the course package [RoboticsLab2026/ros2_sensors_and_actuators](https://github.com/RoboticsLab2026/ros2_sensors_and_actuators), and the arm trajectory controller parameters follow its `iiwa_controllers.yaml`.
- The Husky model and its controller parameters come from Clearpath Robotics' `clearpath_platform_description` and `clearpath_control` packages; the UR5e model comes from Universal Robots' `ur_description`.

## Use of AI tools

This project was developed with the help of Claude (Anthropic) as an assistant, used for searching packages and reference repositories, reading the suggested papers, discussing the system architecture, and drafting configuration and documentation. All code was written, tested and reviewed by the author.

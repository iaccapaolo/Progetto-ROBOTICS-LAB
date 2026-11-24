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
ros2 launch husky_ur_control husky_ur_kdl.launch.py
```

To open another terminal in the same container, from the repository folder on the host:

```bash
./connect.sh
```

Gazebo starts paused and the simulation starts by itself after about 5 s, with the arm held in its home pose (elbow bent, wrist camera looking forward) by the torque controller. In that terminal, drive the base with the keyboard (keys `i`, `,`, `j`, `l`, `k` to stop):

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/platform/cmd_vel_unstamped
```

The arm must stay in its pose while the base moves.

2 s after the simulation starts, the arm flange moves along a straight line from its home position `[0.492, 0.133, 0.488]` to the point `end_position_x/y/z` of `src/husky_ur_control/config/kdl_param.yaml`, `[0.64, 0.133, 0.34]` in the `arm_base_link` frame (x forward, z up). The motion lasts 4 s; the launch terminal prints the tracking error at every step (`The error norm is : ...`, in metres) and then `Trajectory executed successfully ...`.

## Overview

A mobile manipulator (Clearpath Husky with a Universal Robots UR5e arm) must reach a goal along a path where some passages are blocked by light walls. When navigation finds the path blocked, the mobile base aligns with the wall and asks the arm, through ROS 2 actions, to remove it. The arm localizes the wall with a wrist camera, grasps it with a Gazebo detachable joint and moves it out of the way; the base then resumes navigation.

The mobile base and the arm are treated as two cooperating robots, with separate controllers, sensors and topics, and they depend on each other to complete the mission. Since they form a single model in Gazebo, they share one `controller_manager`, loaded by the `ign_ros2_control` plugin: base topics are under `/platform/...`, arm controllers are named `arm_*`.

**Status:** Phase 0 (environment) and phase 1 (robot model: Husky base, UR5e arm, sensors) completed. Phase 2 (arm control) in progress: the arm is torque controlled by the course node `ros2_kdl_node`, adapted to the UR5e, and moves its flange along a Cartesian straight line with closed-loop inverse kinematics and KDL inverse dynamics.

## Repository structure

```text
Progetto-ROBOTICS-LAB/
├── start.sh                     # builds the image if needed, starts the container and builds the workspace (or attaches to it if already running)
├── connect.sh                   # opens another terminal in the running container
├── docker_scripts/              # Dockerfile and course scripts to build and run the container
└── src/                         # ROS 2 packages (mounted into the container workspace)
    ├── husky_ur_description/    # robot description, controllers and Gazebo launch
    │   ├── config/controllers.yaml
    │   ├── launch/gazebo.launch.py
    │   └── urdf/
    │       ├── husky_ur.urdf.xacro       # Husky base + UR5e arm + sensors
    │       ├── arm.ros2_control.xacro    # ros2_control interfaces of the arm
    │       └── sensors.urdf.xacro        # front lidar, wrist RGB-D camera, Gazebo Sensors system
    └── husky_ur_control/        # control nodes (built as the course package ros2_kdl_package)
        ├── config/kdl_param.yaml         # parameters of ros2_kdl_node: trajectory, gains, chain, joints
        ├── launch/husky_ur_kdl.launch.py # whole simulation: robot launch + ros2_kdl_node
        ├── include/                      # KDL classes of the course package (kdl_robot.h, kdl_control.h, kdl_planner.h, utils.h)
        └── src/
            ├── ros2_kdl_node.cpp         # course node adapted to the UR5e: straight line, CLIK, inverse dynamics
            ├── kdl_robot.cpp             # from the course package, chain between named links
            ├── kdl_control.cpp           # from the course package, unchanged
            └── kdl_planner.cpp           # from the course package, unchanged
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

   If the container is already running, `start.sh` opens another terminal in it instead (like `connect.sh`). The container is removed on exit (`--rm`): the source code in `src/` stays on the host, while `build/` and `install/` are rebuilt at every start.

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
ros2 launch husky_ur_control husky_ur_kdl.launch.py
```

As in the course package, the simulation is split into two launch files:

- `husky_ur_description/launch/gazebo.launch.py` (the robot, in place of `iiwa.launch.py`) starts Gazebo Fortress paused with an empty world, publishes the robot description, spawns the robot and bridges the simulated clock and the sensor data to ROS. Once the robot is spawned, it starts the controllers, and 5 s later it starts the simulation. Launched alone, it leaves the arm without torques, so the arm falls.
- `husky_ur_control/launch/husky_ur_kdl.launch.py` (in place of `iiwa_kdl.launch.py`) includes the robot launch and starts `ros2_kdl_node` with the parameters of `config/kdl_param.yaml`.

Launch arguments of `husky_ur_kdl.launch.py`:

| Argument | Default | Values |
| --- | --- | --- |
| `traj_type` | `linear` | `linear`, `circular` |
| `s_type` | `trapezoidal` | `trapezoidal`, `cubic` |
| `cmd_interface` | `effort` | `effort` only, the interface declared by the arm |
| `params_file` | `config/kdl_param.yaml` | YAML with the node parameters |
| `gz_args` | `-v 1 empty.sdf` | Gazebo arguments, passed to the robot launch (`-s -v 1 empty.sdf` without GUI) |

For example `ros2 launch husky_ur_control husky_ur_kdl.launch.py s_type:=cubic`. The linear trajectory has been tested with both time profiles; the circular one has not been tested yet.

### Expected result

- The Husky appears in Gazebo with the UR5e on the front part of its top plate, still, with the elbow bent and the wrist camera looking forward.
- `ros2 control list_controllers` lists `joint_state_broadcaster`, `platform_velocity_controller` and `arm_effort_controller` as **active**.
- The base moves with `teleop_twist_keyboard` on `/platform/cmd_vel_unstamped`, also with the arm mounted.
- The arm is held in the spawn pose by the torque controller from the first simulation step: the arm joints stay within about 1e-6 rad of the home pose with the base still, and within a few mrad while the base accelerates and turns (`ros2 topic echo /platform/joint_states --field position`).
- `ros2 run tf2_ros tf2_echo odom base_link` shows the pose changing while the base moves.
- `/platform/scan` is published at about 10 Hz with frame `lidar_link`; an object placed in front of the base appears in the scan at the expected distance (a 1 m box with its front face 1.67 m from the base centre is measured at 1.14 m, the lidar being 0.53 m ahead of the centre).
- 2 s after the start the flange moves along a straight line from `[0.492, 0.133, 0.488]` to `[0.64, 0.133, 0.34]` in 4 s, with constant orientation. With the base still, the tracking error (`The error norm is`) stays below 0.11 mm and is 0.01 mm at the end, with both the trapezoidal and the cubic profile. If the base starts abruptly at 0.8 m/s while turning during the motion, the error peaks at about 10 mm and is back to 0.08 mm at the end.
- `ros2 run tf2_ros tf2_echo arm_base_link arm_tool0` shows the flange at `[0.492, 0.133, 0.488]` before the motion and at `[0.640, 0.133, 0.340]` after it.
- `/arm/camera/image` is published at about 15 Hz with frame `arm_camera_optical_frame`, and the view follows the wrist. In the home pose the camera looks forward, with the image upright:

  ```bash
  ros2 run rqt_image_view rqt_image_view /arm/camera/image
  ```

### Main topics

| Topic | Type | Description |
| --- | --- | --- |
| `/platform/cmd_vel_unstamped` | `geometry_msgs/msg/Twist` | velocity command for the base |
| `/platform/odom` | `nav_msgs/msg/Odometry` | wheel odometry |
| `/platform/joint_states` | `sensor_msgs/msg/JointState` | states of all joints (wheels and arm), read by `robot_state_publisher` |
| `/arm_effort_controller/commands` | `std_msgs/msg/Float64MultiArray` | joint torques for the arm, published by `ros2_kdl_node` |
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
- **Arm interfaces:** the `ros2_control` block of the arm is written in this package instead of being generated by the UR macro, whose Ignition version only declares position and velocity command interfaces. Each joint declares only the `effort` command interface. With `ign_ros2_control` on Humble, an `effort` command interface puts the joint in effort mode as soon as it is spawned, with zero torque; declaring it together with `position` (as tried in phase 1b) also prevents the joint from following position commands.
- **Arm control node:** the arm is controlled by `ros2_kdl_node` of the course package `ros2_kdl_package`, with its `effort` mode completed and adapted to the UR5e (the changes are tagged `[MOD n]` in the source and listed in [Credits](#credits)). It uses the `KDLRobot`, `KDLController` and `KDLPlanner` classes of the same package on the chain `arm_base_link → arm_tool0`, reads the arm joints by name from `/platform/joint_states` (which also contains the wheels, in any order) and runs one control step for every joint state message, instead of the 100 ms timer of the original, which is too slow for torque control.
- **Inverse dynamics:** `KDLController::idCntr` computes `τ = M(q̈d + Kd·ė + Kp·e) + C + g`, sent to a `JointGroupEffortController`. With `Kp_joint = 100` and `Kd_joint = 20` the error follows `ë + 20ė + 100e = 0`: natural frequency 10 rad/s, critical damping. The controller manager runs at 500 Hz, the joint state rate, so that the torque loop is fast enough.
- **Cartesian trajectory:** a straight line from the initial flange position to `end_position_x/y/z`, planned with `KDLPlanner::linear_traj_trapezoidal` (trapezoidal velocity profile, 4 s total, 1 s acceleration), with the initial orientation kept constant. The line is converted into joint references by the closed-loop inverse kinematics of the velocity mode of the node, `q̇d = J⁺(q)·(ṗd + K·e_p; e_o)` with `K = 10 s⁻¹`, computed on the measured configuration; `qd` is the integral of `q̇d` and `q̈d` its finite difference, and `idCntr` tracks `qd`, `q̇d`, `q̈d`. The time step is `traj_duration / trajectory_len` = 4 s / 2000 = 2 ms, one step per joint state message at 500 Hz.
- **Start delay:** the robot is spawned 0.3 m above the ground and falls about 17 cm when the simulation starts. A trajectory started at the same time is disturbed by the impact (errors of 30–50 mm in the tests), so the node holds the initial configuration for `start_delay = 2 s` before starting it.
- **Home pose:** `[0, -1.57, 1.57, 0, 1.57, -1.57]`, the spawn pose (`initial_value` in the `ros2_control` block); the node starts its joint references from the measured configuration, so the arm is held there without a jerk. The spawn pose of phase 2b, with the arm stretched upwards, is a singular configuration (smallest singular value of the Jacobian equal to 0), where the pseudoinverse cannot be used; the new pose has the elbow bent (smallest singular value 0.21) and the wrist camera looking forward with the image upright, as needed by the vision phase.
- **Reach:** the end point must stay within about 0.80 m of the arm base, below the 0.85 m reach of the UR5e: a point out of reach drives the references into the stretched-arm singularity.
- **Start without falling:** with zero torque between the spawn and the controller activation the arm would fall. Gazebo starts paused: the spawners load the controllers and wait for the first simulation step to activate them (`--switch-timeout`), `ros2_kdl_node` is ready and waiting for the first joint states, and the robot launch file starts the simulation 5 s after the spawn through the world control service. From the first step the arm receives the gravity compensation torques.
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
- [ ] Phase 2 — Arm alone
  - [x] 2a — KDL classes of the course package in the workspace
  - [x] 2b — Arm torque control: KDL inverse dynamics holding the pose, paused start
  - [x] 2c — Cartesian trajectory with the course planner: straight line, CLIK, inverse dynamics tracking
  - [ ] 2d — Grasp with a Gazebo detachable joint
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

### Phase 2a–2b — Arm torque control

- **new** `src/husky_ur_control/`: control package (`package.xml`, `CMakeLists.txt`)
- **new** `src/husky_ur_control/include/`, `src/kdl_robot.cpp`, `src/kdl_control.cpp`: KDL classes copied from the course package; KDL chain between named links
- **new** `src/husky_ur_control/src/arm_control_node.cpp`: arm inverse dynamics control
- **new** `src/husky_ur_control/config/arm_control.yaml`: chain, joints, home pose, gains
- **mod.** `urdf/arm.ros2_control.xacro`: effort command interface instead of position
- **mod.** `config/controllers.yaml`: arm effort controller instead of the trajectory controller; update rate 500 Hz
- **mod.** `launch/gazebo.launch.py`: paused start, arm control node, simulation start after the controllers
- **mod.** `package.xml`: effort controllers and control package dependencies
- **mod.** `README.md`: arm control, paused start

### Phase 2c — Cartesian trajectory

- **new** `src/husky_ur_control/include/kdl_planner.h`, `src/kdl_planner.cpp`: planner copied from the course package, unchanged
- **new** `src/husky_ur_control/src/ros2_kdl_node.cpp`: course node, effort mode completed and adapted to the UR5e
- **deleted** `src/husky_ur_control/src/arm_control_node.cpp`: replaced by the course node
- **new** `src/husky_ur_control/launch/husky_ur_kdl.launch.py`: course launch, robot launch and course node
- **new** `src/husky_ur_control/config/kdl_param.yaml`: parameters of the course node (replaces `arm_control.yaml`)
- **mod.** `src/husky_ur_control/CMakeLists.txt`, `package.xml`: from the course package
- **mod.** `launch/gazebo.launch.py`: arm control node moved to the control package launch
- **mod.** `package.xml`: control package dependency removed
- **mod.** `urdf/arm.ros2_control.xacro`: new spawn pose, away from singularities
- **mod.** `urdf/husky_ur.urdf.xacro`: comment updated to the effort interface
- **mod.** `start.sh`: attaches to the container if it is already running
- **mod.** `README.md`: Cartesian trajectory, home pose, tracking results

## Credits

- The Docker scripts in `docker_scripts/` come from the course repository [RoboticsLab2026/ros2_docker_scripts](https://github.com/RoboticsLab2026/ros2_docker_scripts). Changes made for this project:
  - **`Dockerfile`:** added a separate block with the project dependencies (Clearpath Husky description and simulator, UR description, KDL, Nav2, slam_toolbox, aruco_ros, image tools, keyboard teleop). The original blocks are unchanged.
  - **`docker_run_container.sh`:** added `--gpus all` and the NVIDIA environment variables to the `docker run` command, to render Gazebo on the NVIDIA GPU of a hybrid-graphics laptop (PRIME offload); arguments after the third one are passed to `docker run` as the command to execute in the container (`"${@:4}"`), which `start.sh` uses to build the workspace at startup. With three arguments the script behaves as the original.
  - `start.sh` and `connect.sh` are new wrappers around the course scripts; `start.sh` computes the path of `src/` relative to the home directory, as `docker_run_container.sh` expects.
- The launch file follows the structure of `iiwa.launch.py` in the course package [RoboticsLab2026/ros2_sensors_and_actuators](https://github.com/RoboticsLab2026/ros2_sensors_and_actuators), and the arm trajectory controller parameters of phase 1b followed its `iiwa_controllers.yaml`.
- `husky_ur_control/include/` and `src/kdl_robot.cpp`, `src/kdl_control.cpp`, `src/kdl_planner.cpp` come from the course package `ros2_kdl_package` (RoboticsLab2026). Changes: `KDLRobot` builds the chain between two links given by name (the original takes the tree root and its second-last segment, which for this robot is not the arm), and two Jacobians in `KDLRobot::update` are sized on the number of joints instead of 7.
- `husky_ur_control/src/ros2_kdl_node.cpp` is `ros2_kdl_node.cpp` of the same package. The position and velocity modes are unchanged; the changes, tagged `[MOD 1]`–`[MOD 12]` in the source, are:
  - new parameters: chain links, arm joint names, inverse dynamics gains, start delay;
  - KDL chain between named links; UR5e joint limits and 6 commands instead of 7;
  - joint states read by name from `/platform/joint_states`, with one control step for every message instead of the 100 ms timer;
  - the "no data received" message printed once (the simulation starts paused);
  - the line starts from the current flange position, without the original offset;
  - effort mode: the CLIK of the velocity mode gives `q̇d`, integrated to `qd` and differentiated to `q̈d`, tracked with `KDLController::idCntr` (the original sends a test sinusoid), also after the end of the trajectory; the controller is a member instead of a local variable of the constructor;
  - the KDL model is updated with the latest measurement before the command is computed;
  - the initial configuration is held for `start_delay` before the trajectory starts.
- `husky_ur_control/launch/husky_ur_kdl.launch.py` follows `iiwa_kdl.launch.py` of the same package: it includes the robot launch of this project instead of `iiwa.launch.py` (so the `OpaqueFunction` that computes its arguments is not needed), accepts only the `effort` command interface and sets `use_sim_time`. `config/kdl_param.yaml` has the same name and structure as the course one. `CMakeLists.txt` is the course one without the `ros2_kdl_node_example` target; `package.xml` keeps the course dependencies, with `husky_ur_description` in place of `iiwa_bringup`.
- The Husky model and its controller parameters come from Clearpath Robotics' `clearpath_platform_description` and `clearpath_control` packages; the UR5e model comes from Universal Robots' `ur_description`.

## Use of AI tools

This project was developed with the help of Claude (Anthropic) as an assistant, used for searching packages and reference repositories, reading the suggested papers, discussing the system architecture, proposing code changes and configuration, testing them in throwaway containers, and drafting the documentation. The author inserted every change in the repository, ran the tests in the simulation and reviewed the code.

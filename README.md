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

`start.sh` builds the Docker image the first time, starts the container with the repository's `src/` folder mounted as the ROS 2 workspace, builds the workspace and opens a shell with the environment already sourced. In that shell, the whole mission in one launch (simulation, arm control, vision, navigation, alignment and mission coordinator):

```bash
ros2 launch husky_ur_navigation mission.launch.py
```

The robot drives towards the second room, finds the door closed by the wall, aligns in front of it, removes it with the arm and reaches the goal; the coordinator prints each step and ends with `Mission completed in ... s`, then the launch closes (see [Mission](#mission)). To start only the simulation with the arm, for the steps by hand:

```bash
ros2 launch husky_ur_control husky_ur_kdl.launch.py
```

To open another terminal in the same container, from the repository folder on the host:

```bash
./connect.sh
```

Gazebo starts paused with the robot in the arena, two rooms joined by a door that a light wall closes, and the simulation starts by itself after about 5 s, with the arm held in its home pose (elbow bent, gripper and wrist camera looking down) by the torque controller. The world with the robot and one wall right in front of it, used for the arm alone, is selected with the `world` argument:

```bash
ros2 launch husky_ur_control husky_ur_kdl.launch.py world:=wall
```

In another terminal, drive the base with the keyboard (keys `i`, `,`, `j`, `l`, `k` to stop):

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/platform/cmd_vel_unstamped
```

The arm must stay in its pose while the base moves.

The arm stays in its home pose, with the grasp point at `[0.492, 0.133, 0.468]` in the `arm_base_link` frame (x forward, z up), until it receives a goal: the launch terminal prints `No initial motion: holding the home pose`. Before a grasp, the arm is sent to the observation pose, 40 cm above the wall, where the wrist camera sees the ArUco marker on top of it:

```bash
ros2 action send_goal --feedback /arm/move_arm husky_ur_interfaces/action/MoveArm "{pose: {position: {x: 0.62, y: 0.0, z: 0.40}, orientation: {x: 0.0, y: 1.0, z: 0.0, w: 0.0}}}"
```

Every motion lasts 2 s; the action prints the position error as feedback and the final error as result, and the launch terminal prints `Motion started` at the start and `Motion completed` at the end, with the mean, maximum and final position and orientation errors. The same goal can be published without feedback on the topic `/arm/goal_pose` (`geometry_msgs/msg/Pose`). With `initial_motion: true` in `src/husky_ur_control/config/kdl_param.yaml` the arm goes to the observation pose by itself 2 s after the start (the point `end_position_x/y/z`), as in the course node.

In the `wall` world the arm then grasps the wall found by the camera and moves it: see [Grasping the wall](#grasping-the-wall). In the arena the base first has to reach the wall: see [Navigation of the base](#navigation-of-the-base).

## Overview

A mobile manipulator (Clearpath Husky with a Universal Robots UR5e arm) must reach a goal along a path where some passages are blocked by light walls. When navigation finds the path blocked, the mobile base aligns with the wall and asks the arm, through ROS 2 actions, to remove it. The arm localizes the wall with a wrist camera, grasps it with a Gazebo detachable joint and moves it out of the way; the base then resumes navigation.

The mobile base and the arm are treated as two cooperating robots, with separate controllers, sensors and topics, and they depend on each other to complete the mission. Since they form a single model in Gazebo, they share one `controller_manager`, loaded by the `ign_ros2_control` plugin: base topics are under `/platform/...`, arm controllers are named `arm_*`.

**Status:** Phase 0 (environment), phase 1 (robot model: Husky base, UR5e arm, sensors), phase 2 (arm alone), phase 3 (arm vision), phase 4 (base navigation) and phase 5 (integration) completed; the success criteria of phase 5 are defined, their measurement over repeated missions is still to be run. Phase 6 (extensions) is in progress: the code has been prepared for the extensions and the odometry of the base is now an EKF of `robot_localization`, fusing the wheels with the gyroscope of a simulated IMU. The arm is torque controlled by the course node `ros2_kdl_node`, adapted to the UR5e: it moves the grasp point to goal poses received as action goals, position and orientation, along Cartesian straight lines with closed-loop inverse kinematics and KDL inverse dynamics, and grasps a wall with a Gazebo detachable joint, with the wall added to the dynamic model while it is held. The pose of the wall comes from an ArUco marker on its top, detected by `aruco_ros` in the wrist camera images; a grasp node turns it into the goals of the grasp sequence and checks with TF that the gripper is on the plate before attaching. The base navigates on a map of the arena built with `slam_toolbox`, with AMCL and Nav2 configured from the course package `ros2_fra2mo`; when the wall closes the door, a node detects the blocked passage from the Nav2 recoveries and the costmap and stops the base, and a lidar node fits a line to the face of the wall and brings the base in front of it, facing it, at the grasp distance. Each step is a ROS 2 action (arm motion, base alignment, grasp step), with feedback and result, and a mission coordinator runs them in sequence, with a timeout for each step, from a single launch file.

## Repository structure

```text
Progetto-ROBOTICS-LAB/
├── start.sh                     # builds the image if needed, starts the container and builds the workspace (or attaches to it if already running)
├── connect.sh                   # opens another terminal in the running container
├── docker_scripts/              # Dockerfile and course scripts to build and run the container
└── src/                         # ROS 2 packages (mounted into the container workspace)
    ├── husky_ur_description/    # robot description, controllers, worlds and Gazebo launch
    │   ├── config/controllers.yaml
    │   ├── config/localization.yaml      # EKF of robot_localization: wheel odometry and IMU gyroscope
    │   ├── launch/gazebo.launch.py       # robot in Gazebo; argument world (arena or wall)
    │   ├── models/wall/                  # the wall to remove: model.sdf, model.config, textures/aruco-201.png
    │   ├── worlds/arena.sdf              # two rooms joined by a door, closed by the wall
    │   ├── worlds/wall.sdf               # empty world with the wall in front of the robot (arm alone)
    │   ├── worlds/office.sdf             # world never mapped: two rooms joined by a corridor (navigation without a map)
    │   └── urdf/
    │       ├── husky_ur.urdf.xacro       # Husky base + UR5e arm + sensors + gripper
    │       ├── arm.ros2_control.xacro    # ros2_control interfaces of the arm
    │       ├── sensors.urdf.xacro        # front lidar, IMU, wrist RGB-D camera, Gazebo Sensors and Imu systems, ground truth
    │       └── gripper.urdf.xacro        # magnetic gripper plate and Gazebo DetachableJoint
    ├── husky_ur_control/        # control nodes (built as the course package ros2_kdl_package)
    │   ├── config/kdl_param.yaml         # parameters of ros2_kdl_node and aruco_grasp_node
    │   ├── launch/husky_ur_kdl.launch.py # whole simulation: robot launch, ros2_kdl_node, aruco_ros, grasp node; wall payload read from the wall model
    │   ├── include/                      # KDL classes of the course package (kdl_robot.h, kdl_control.h, kdl_planner.h, utils.h)
    │   └── src/
    │       ├── ros2_kdl_node.cpp         # course node adapted to the UR5e: pose goals (action MoveArm), CLIK with orientation, inverse dynamics, payload
    │       ├── aruco_grasp_node.cpp      # grasp steps from the marker pose (action GraspStep), with checks before descent and attach
    │       ├── kdl_robot.cpp             # from the course package, chain between named links, payload at the tip
    │       ├── kdl_control.cpp           # from the course package, unchanged
    │       └── kdl_planner.cpp           # from the course package, unchanged
    ├── husky_ur_interfaces/     # actions of the mission steps (structure of the course package ros2_package_interfaces)
    │   └── action/                       # MoveArm, AlignBase, GraspStep
    └── husky_ur_navigation/     # map and navigation of the base (structure of the course package ros2_fra2mo)
        ├── config/slam.yaml              # slam_toolbox parameters (course file adapted to the Husky)
        ├── config/navigation.yaml        # AMCL and Nav2 parameters (course file adapted to the Husky)
        ├── config/mission.yaml           # parameters of the mission coordinator, arm poses by name
        ├── launch/husky_slam.launch.py   # SLAM of the arena, without the wall (from fra2mo_slam.launch.py)
        ├── launch/husky_navigation.launch.py # Nav2 with the saved map and AMCL, or with SLAM (use_slam); command relay, RViz
        ├── launch/mission.launch.py      # whole mission: simulation, navigation, alignment, coordinator
        ├── maps/arena.pgm, arena.yaml    # map of the arena built with SLAM
        ├── rviz/                         # RViz views of the course package
        ├── scripts/
        │   ├── cmd_vel_relay.py          # Nav2 commands (/cmd_vel) to the base controller
        │   ├── blocked_passage.py        # goal with detection of a blocked passage (from reach_goal.py)
        │   └── mission_coordinator.py    # the mission, step after step, through the actions
        └── src/laser_align_node.cpp      # base in front of the wall, facing it, from the line fitted to the scan (action AlignBase)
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

- `husky_ur_description/launch/gazebo.launch.py` (the robot, in place of `iiwa.launch.py`) starts Gazebo Fortress paused with the world `worlds/<world>.sdf`, publishes the robot description, spawns the robot and bridges to ROS the simulated clock, the sensor data and the gripper topics. Once the robot is spawned, it starts the controllers; 4 s later it releases the gripper (the detachable joint attaches the wall at start) and 5 s later it starts the simulation. Launched alone, it leaves the arm without torques, so the arm falls.
- `husky_ur_control/launch/husky_ur_kdl.launch.py` (in place of `iiwa_kdl.launch.py`) includes the robot launch and starts `ros2_kdl_node` with the parameters of `config/kdl_param.yaml`, plus mass, centre of mass and inertia of the wall read from `models/wall/model.sdf`. It also starts the ArUco detector `aruco_ros single` on the wrist camera and `aruco_grasp_node`, with its section of the same YAML file.

Launch arguments of `husky_ur_kdl.launch.py`:

| Argument | Default | Values |
| --- | --- | --- |
| `traj_type` | `linear` | `linear`, `circular` |
| `s_type` | `trapezoidal` | `trapezoidal`, `cubic` |
| `cmd_interface` | `effort` | `effort` only, the interface declared by the arm |
| `params_file` | `config/kdl_param.yaml` | YAML with the node parameters |
| `world` | `arena` | `arena` (navigation), `wall` (arm alone), passed to the robot launch |
| `gz_args` | `-v 1 <share>/worlds/<world>.sdf` | Gazebo arguments, passed to the robot launch |

For example `ros2 launch husky_ur_control husky_ur_kdl.launch.py s_type:=cubic`. The linear trajectory has been tested with both time profiles; the circular one has not been tested yet. Goals on `/arm/goal_pose` are accepted only with `traj_type:=linear`.

To run without the GUI, pass the world file again with `-s`:

```bash
ros2 launch husky_ur_control husky_ur_kdl.launch.py world:=wall \
  gz_args:="-s -v 1 $(ros2 pkg prefix husky_ur_description)/share/husky_ur_description/worlds/wall.sdf"
```

The world inside each file has the same name as the file (`<world name="arena">` in `arena.sdf`), because the robot launch builds from the `world` argument both the file path and the services `/world/<world>/control`, which starts the simulation, and `/world/<world>/remove`, which the SLAM launch uses to remove the wall. With a world named differently the simulation stays paused.

### Expected result

The arm results below are in the `wall` world (`world:=wall`), measured in phases 2 and 3 with the first motion to the observation pose at 30 cm (`initial_motion: true`, `end_position_z: 0.30`); since phase 4 the arm waits in the home pose and the observation pose is at 40 cm. The navigation results are in [Navigation of the base](#navigation-of-the-base).

- The Husky appears in Gazebo with the UR5e on the front part of its top plate, still, with the elbow bent and the gripper looking down, and a red wall 0.8 m ahead, turned by 20°, with a white grasp plate and the ArUco marker 201 on top.
- `ros2 control list_controllers` lists `joint_state_broadcaster`, `platform_velocity_controller` and `arm_effort_controller` as **active**.
- The base moves with `teleop_twist_keyboard` on `/platform/cmd_vel_unstamped`, also with the arm mounted.
- The arm is held in the spawn pose by the torque controller from the first simulation step: the arm joints stay within about 1e-6 rad of the home pose with the base still, and within a few mrad while the base accelerates and turns (`ros2 topic echo /platform/joint_states --field position`).
- `ros2 run tf2_ros tf2_echo odom base_link` shows the pose changing while the base moves.
- `/platform/scan` is published at about 10 Hz with frame `lidar_link`; an object placed in front of the base appears in the scan at the expected distance (a 1 m box with its front face 1.67 m from the base centre is measured at 1.14 m, the lidar being 0.53 m ahead of the centre).
- 2 s after the start the grasp point moves along a straight line from `[0.492, 0.133, 0.468]` to `[0.55, 0.0, 0.30]` in 4 s, with constant orientation. With the base still, the tracking error printed at the end of the motion (`Motion completed`) stays below 0.11 mm. In phase 2c (flange line of 15 cm forward and 15 cm down) the error was 0.01 mm at the end with both the trapezoidal and the cubic profile; with the base starting abruptly at 0.8 m/s while turning during the motion, it peaked at about 10 mm and was back to 0.08 mm at the end.
- `ros2 run tf2_ros tf2_echo arm_base_link arm_grasp_point` shows the grasp point at `[0.550, 0.000, 0.300]` after the first motion, with quaternion `[0, 1, 0, 0]` (tool z axis pointing down).
- From the observation pose `aruco_ros` detects the marker: `/aruco_single/pose`, in `arm_base_link`, gives about `[0.558, 0.001, -0.003]` with yaw 0.353 rad. Against the true pose from Gazebo (the base moves back 7.7 mm when it lands after the spawn) the errors are 0.6, 0.2 and 1.5 mm and 0.2° in yaw. `rqt_image_view /aruco_single/result` shows the marker with its axes.
- At start `/arm/gripper/state` reports `detached` and `ign model -m wall -p` gives the wall at `[0.80, 0, 0.175]` with yaw 0.35 rad, unmoved.
- The grasp sequence of [Grasping the wall](#grasping-the-wall) picks the wall, turns it to 90° in the air and puts it down upright in the deposit area. With the goals written by hand (phase 2d) the tracking error stayed below 0.24 mm while carrying the wall and the orientation error below 3·10⁻³ rad, and the wall was put down at `[0.593, 0.558, 0.175]` (world frame), about 1 cm from the expected point because the gripper took it 7.7 mm off centre; with the marker the gripper is placed on the centre of the plate.
- An `attach` step sent with the gripper away from the plate fails (`ABORTED`, `gripper off the plate ...`; until phase 4 `Attach rejected: ...`), and if the wall is moved after `approach`, `grasp` starts a new approach on the new pose instead of descending and ends with `the wall moved: new approach done, send 'grasp' again`.
- `/arm/camera/image` is published at about 15 Hz with frame `arm_camera_optical_frame`, and the view follows the wrist. In the home pose the camera looks down:

  ```bash
  ros2 run rqt_image_view rqt_image_view /arm/camera/image
  ```

### Main topics

| Topic | Type | Description |
| --- | --- | --- |
| `/platform/cmd_vel_unstamped` | `geometry_msgs/msg/Twist` | velocity command for the base |
| `/platform/odom` | `nav_msgs/msg/Odometry` | wheel odometry, with covariances, input of the EKF |
| `/platform/odom/filtered` | `nav_msgs/msg/Odometry` | odometry of the EKF (wheels and gyroscope), read by Nav2 |
| `/platform/imu` | `sensor_msgs/msg/Imu` | IMU of the base, 100 Hz; the EKF uses its yaw rate |
| `/platform/ground_truth` | `nav_msgs/msg/Odometry` | true pose of the base from Gazebo, only to measure the estimation errors |
| `/platform/joint_states` | `sensor_msgs/msg/JointState` | states of all joints (wheels and arm), read by `robot_state_publisher` |
| `/arm_effort_controller/commands` | `std_msgs/msg/Float64MultiArray` | joint torques for the arm, published by `ros2_kdl_node` |
| `/arm/goal_pose` | `geometry_msgs/msg/Pose` | goal pose of the grasp point in `arm_base_link`, read by `ros2_kdl_node` |
| `/arm/gripper/attach`, `/arm/gripper/detach` | `std_msgs/msg/Empty` | attach and release the wall (bridged to the Gazebo detachable joint) |
| `/arm/gripper/state` | `std_msgs/msg/String` | `attached` or `detached`, from Gazebo; read by `ros2_kdl_node` to update the payload |
| `/aruco_single/pose` | `geometry_msgs/msg/PoseStamped` | pose of the marker in `arm_base_link`, from `aruco_ros`; remapped to the input `wall_pose` of `aruco_grasp_node` |
| `/aruco_single/result` | `sensor_msgs/msg/Image` | camera image with the detected marker drawn |
| `/arm/move_arm` | `husky_ur_interfaces/action/MoveArm` | action of `ros2_kdl_node`: goal pose of the grasp point, feedback with the error, result with the final error |
| `/arm/grasp_step` | `husky_ur_interfaces/action/GraspStep` | action of `aruco_grasp_node`: one step of the grasp sequence (`approach` … `release`) |
| `/platform/align_base` | `husky_ur_interfaces/action/AlignBase` | action of `laser_align_node`: base in front of the wall at the given distance |
| `/platform/scan` | `sensor_msgs/msg/LaserScan` | front 2D lidar, 180° field of view |
| `/arm/camera/image` | `sensor_msgs/msg/Image` | wrist camera, colour image |
| `/arm/camera/depth_image` | `sensor_msgs/msg/Image` | wrist camera, depth image |
| `/arm/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | wrist camera, intrinsic parameters |
| `/map` | `nav_msgs/msg/OccupancyGrid` | static map, from `slam_toolbox` while mapping, from `map_server` while navigating |
| `/amcl_pose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | pose of the base in `map`, estimated by AMCL |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | velocity command of Nav2, relayed to `/platform/cmd_vel_unstamped` |
| `/plan` | `nav_msgs/msg/Path` | global path of the Nav2 planner |
| `/global_costmap/costmap` | `nav_msgs/msg/OccupancyGrid` | global costmap: map, obstacles seen by the lidar, inflation |
| `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | navigation goal (action), used by RViz, `blocked_passage.py` and the coordinator |
| `/tf` | `tf2_msgs/msg/TFMessage` | includes `odom → base_link` from the EKF (from the wheel controller until phase 5) and `map → odom` from SLAM or AMCL |
| `/clock` | `rosgraph_msgs/msg/Clock` | simulated time from Gazebo |

### Grasping the wall

With the arm at the observation pose (goal above, or the first motion with `initial_motion: true`), send the steps of the grasp sequence to `aruco_grasp_node` as goals of the action `/arm/grasp_step`, one at a time: each command returns when its step is over, with `SUCCEEDED` or with the reason of the failure.

```bash
ros2 action send_goal --feedback /arm/grasp_step husky_ur_interfaces/action/GraspStep "{command: approach}"  # 30 cm above the marker, aligned
ros2 action send_goal --feedback /arm/grasp_step husky_ur_interfaces/action/GraspStep "{command: grasp}"     # check the marker again, then down on the plate
ros2 action send_goal /arm/grasp_step husky_ur_interfaces/action/GraspStep "{command: attach}"               # only if the gripper is on the plate
ros2 action send_goal --feedback /arm/grasp_step husky_ur_interfaces/action/GraspStep "{command: lift}"
ros2 action send_goal --feedback /arm/grasp_step husky_ur_interfaces/action/GraspStep "{command: place}"     # deposit point, wall turned to 90 degrees
ros2 action send_goal --feedback /arm/grasp_step husky_ur_interfaces/action/GraspStep "{command: lower}"
ros2 action send_goal --feedback /arm/grasp_step husky_ur_interfaces/action/GraspStep "{command: release}"   # detach, then the arm moves up
```

Check the wall with `ign model -m wall -p`. The deposit point and the yaw of the wall there are parameters of `aruco_grasp_node` in `kdl_param.yaml`.

#### Goals by hand

Goals can also be sent directly to `ros2_kdl_node`, as in phase 2d. Send one goal at a time and wait for the arm to stop before the next one: a goal received while the arm is moving is rejected (`Goal rejected: the arm is still moving`). The orientation is the quaternion of the grasp point in `arm_base_link`: `[0, 1, 0, 0]` is the gripper looking down, and a rotation ψ about the vertical gives `[-sin(ψ/2), cos(ψ/2), 0, 0]`. The orientation must always be given, because the default quaternion `[0, 0, 0, 1]` would turn the gripper upwards.

```bash
# 1. align with the wall (yaw 0.35 rad), 15 cm above it
ros2 topic pub --once /arm/goal_pose geometry_msgs/msg/Pose "{position: {x: 0.55, y: 0.0, z: 0.15}, orientation: {x: -0.1741, y: 0.9847, z: 0.0, w: 0.0}}"
# 2. down on the grasp plate
ros2 topic pub --once /arm/goal_pose geometry_msgs/msg/Pose "{position: {x: 0.55, y: 0.0, z: -0.004}, orientation: {x: -0.1741, y: 0.9847, z: 0.0, w: 0.0}}"
# 3. grasp (the node prints "Object attached: payload of 1.00 kg added to the model")
ros2 topic pub --once /arm/gripper/attach std_msgs/msg/Empty "{}"
# 4. lift, above the top plate of the Husky
ros2 topic pub --once /arm/goal_pose geometry_msgs/msg/Pose "{position: {x: 0.55, y: 0.0, z: 0.35}, orientation: {x: -0.1741, y: 0.9847, z: 0.0, w: 0.0}}"
# 5. to the side, turning the wall to 90 degrees
ros2 topic pub --once /arm/goal_pose geometry_msgs/msg/Pose "{position: {x: 0.35, y: 0.55, z: 0.35}, orientation: {x: -0.7071, y: 0.7071, z: 0.0, w: 0.0}}"
# 6. down to the ground
ros2 topic pub --once /arm/goal_pose geometry_msgs/msg/Pose "{position: {x: 0.35, y: 0.55, z: 0.005}, orientation: {x: -0.7071, y: 0.7071, z: 0.0, w: 0.0}}"
# 7. release
ros2 topic pub --once /arm/gripper/detach std_msgs/msg/Empty "{}"
# 8. up
ros2 topic pub --once /arm/goal_pose geometry_msgs/msg/Pose "{position: {x: 0.35, y: 0.55, z: 0.25}, orientation: {x: -0.7071, y: 0.7071, z: 0.0, w: 0.0}}"
```

Check the wall with `ign model -m wall -p`.

### Navigation of the base

All the commands below run in the `arena` world, the default. Start a new simulation each time: the wheel odometry must start from zero, at the pose where the map frame was anchored.

#### Mapping

The map `husky_ur_navigation/maps/arena.yaml` is in the repository. To build it again:

```bash
ros2 launch husky_ur_control husky_ur_kdl.launch.py
# in another terminal, after "Motion completed"
ros2 launch husky_ur_navigation husky_slam.launch.py
# in another terminal: drive slowly through both rooms, close to the walls
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/platform/cmd_vel_unstamped
# when the whole arena is in the map
cd ~/ros2_ws/src/husky_ur_navigation/maps && ros2 run nav2_map_server map_saver_cli -f arena --ros-args -p save_map_timeout:=10.0
```

The SLAM launch removes the wall from the simulation, so that it does not enter the static map, and opens RViz with the map being built. Rotate slowly (about 0.2 rad/s): skid-steer rotations are the main error of the wheel odometry.

#### Localization and navigation

```bash
ros2 launch husky_ur_navigation husky_navigation.launch.py
```

The launch starts the map server with `maps/arena.yaml`, AMCL with the initial pose `(0, 0, 0)`, Nav2, the relay of the Nav2 commands to the base and RViz. In RViz the scan must lie on the walls of the map (otherwise set the pose with "2D Pose Estimate"); a goal is sent with "Nav2 Goal", or from a terminal:

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose "{pose: {header: {frame_id: map}, pose: {position: {x: 2.0, y: 1.0}, orientation: {z: 0.0, w: 1.0}}}}" --feedback
```

#### Blocked passage and alignment

With the navigation running, the goal in the second room is sent by a node that detects the blocked passage and stops the base; then the lidar node brings the base in front of the wall:

```bash
ros2 run husky_ur_navigation laser_align_node --ros-args -p use_sim_time:=true -r cmd_vel:=/platform/cmd_vel_unstamped -r scan:=/platform/scan
# in another terminal
ros2 run husky_ur_navigation blocked_passage.py --ros-args -p use_sim_time:=true -p goal_x:=6.0 -p goal_y:=0.0
# after "passage blocked, run the laser alignment"
ros2 action send_goal --feedback /platform/align_base husky_ur_interfaces/action/AlignBase "{target_distance: 0.75}"
# after "Base aligned": observation pose
ros2 action send_goal /arm/move_arm husky_ur_interfaces/action/MoveArm "{pose: {position: {x: 0.62, y: 0.0, z: 0.40}, orientation: {x: 0.0, y: 1.0, z: 0.0, w: 0.0}}}"
```

Then the arm removes the wall with the commands of [Grasping the wall](#grasping-the-wall). Without the wall (`ign service -s /world/arena/remove --reqtype ignition.msgs.Entity --reptype ignition.msgs.Boolean --timeout 3000 --req 'name: "wall" type: MODEL'`), `blocked_passage.py` reaches the goal and prints `Goal reached`.

#### Expected result

- **Map:** 184 × 96 cells of 5 cm, origin `[-0.83, -2.05]`: both rooms, the outer walls and the divider with the door open, without double walls. The whole map is turned by about 5° with respect to the axes of the Gazebo world: the map frame is anchored to the odometry at the start, so map coordinates differ from world coordinates by that rotation. In the map frame the robot starts at `(0, 0)` with a yaw of about 0.087 rad (5°), the initial pose given to AMCL: with yaw 0 the scan was turned by 5° with respect to the map, the far walls appeared about 17 cm off their mapped position and were taken for obstacles.
- **Navigation:** the scan lies on the walls of the map and the particles of AMCL gather around the robot; goals in the first room are reached, with slow rotations.
- **Blocked passage:** heading to the second room, the base sees the wall in the door, Nav2 fails to plan and starts a recovery; the node cancels the goal, which stops the base, and prints `Path to the goal blocked`, then `Obstacle at (x, y) in the map frame, d m from the base: passage blocked, run the laser alignment`, with the obstacle in the door.
- **Alignment:** the base moves along an arc to the point 0.75 m in front of the centre of the wall face, turns on the spot until it faces the wall, then moves straight to correct the distance; the node prints `Base aligned: wall face at 0.75x m, yaw error ..., position error ...` and the action ends with `SUCCEEDED`. In a phase 4 test started 2.8 m away from the wall the base reached the point within 8 cm, following the wall in every scan; with the straight correction of phase 5 the face is within 2 cm of 0.75 m.
- **Grasp:** from the observation pose `(0.62, 0, 0.40)` the camera sees the marker in the middle of the image, and the grasp sequence removes the wall.

### Mission

```bash
ros2 launch husky_ur_navigation mission.launch.py
```

The launch starts the simulation with the arm (`husky_ur_kdl.launch.py`), and after `nav_delay` seconds, when the robot is in the running simulation, the navigation (`husky_navigation.launch.py`), `laser_align_node` and `mission_coordinator.py`. The coordinator waits for Nav2 and for the three action servers, then:

1. sends the goal in the second room with Nav2; at the first recovery it cancels the goal and checks the obstacle in the costmap, as `blocked_passage.py`;
2. aligns the base in front of the wall (`AlignBase`, 0.75 m);
3. moves the arm to the observation pose (`MoveArm`);
4. runs the grasp steps (`GraspStep`): `approach` and `grasp` up to 3 times (marker not yet detected, wall moved), then `attach`, `lift`, `place`, `lower`, `release`; the arm goes back to the observation pose;
5. clears the costmaps, where the wall is still marked, and sends the goal again.

Every step has a timeout (60 s for the alignment, 30 s for an arm motion or a grasp step); the mission stops at the first failure and prints `Mission failed: <step>`.

| Argument | Default | Description |
| --- | --- | --- |
| `world` | `arena` | world of the simulation: `arena`, `office`, `wall` |
| `rviz` | `true` | start RViz with the navigation view |
| `mission` | `true` | start the coordinator; `false` starts all the other nodes, for the steps by hand |
| `nav_delay` | `15.0` | seconds between the simulation and the navigation |
| `use_slam` | `false` | navigation without a prior map (SLAM and Nav2); the coordinator runs only with `false` |
| `remove_wall` | `false` | with `use_slam`: remove the movable wall, to test the navigation alone |
| `goal_x`, `goal_y`, `goal_yaw` | `6.0`, `0.0`, `0.0` | final goal in the map frame (m, rad; write `6.0`, not `6`) |

**Result:** in the arena the mission is completed: the base stops about 3 m from the door, aligns in about 12 s, the arm moves the wall to the side and the base reaches the goal in the second room.

**Success criteria** (to be measured over repeated missions, see [Roadmap](#roadmap)): mission completed in at least 9 runs out of 10; after the alignment, wall face within 2 cm of 0.75 m and yaw within 0.02 rad; grasp at the first attempt in at least 9 runs out of 10; mean and maximum mission time.

### Design notes

- **Base model:** the Husky is the `a200` macro from Clearpath's `clearpath_platform_description`, used unchanged. Our Xacro declares the macro's arguments before including it (simulation mode, empty namespace, our controllers file), so our defaults take precedence.
- **Base controller:** `diff_drive_controller`, since the two wheels on each side receive the same command (skid steer). Wheel separation and radius come from Clearpath's configuration. The separation multiplier accounts for the lateral slip of the wheels while turning: Clearpath's value for the real robot, 1.875, gave in Gazebo an odometry rotation 5% larger than the true one, so it was calibrated to `1.90` by turning on the spot at 0.2 rad/s and comparing the odometry with the pose from Gazebo (ratio 1.053 with 1.875, 0.963 with 1.92). Until phase 5, unlike Clearpath, `enable_odom_tf` was `true`, because Nav2 needs the `odom → base_link` transform and no EKF was used; since phase 6 it is `false`, as in Clearpath's `control.yaml`, and the controller publishes only the message `/platform/odom`, with Clearpath's covariances (0.001 on the translations, 0.01 on the yaw rate, the least reliable measurement because of the slip).
- **Arm model:** the UR5e is the `ur_robot` macro from `ur_description`, mounted on Clearpath's `default_mount` frame (top plate), 25 cm forward of the base centre. All arm links and joints use the `arm_` prefix, because both the Husky and the UR define a `base_link`.
- **Arm interfaces:** the `ros2_control` block of the arm is written in this package instead of being generated by the UR macro, whose Ignition version only declares position and velocity command interfaces. Each joint declares only the `effort` command interface. With `ign_ros2_control` on Humble, an `effort` command interface puts the joint in effort mode as soon as it is spawned, with zero torque; declaring it together with `position` (as tried in phase 1b) also prevents the joint from following position commands.
- **Arm control node:** the arm is controlled by `ros2_kdl_node` of the course package `ros2_kdl_package`, with its `effort` mode completed and adapted to the UR5e (the changes are listed in [Credits](#credits)). It uses the `KDLRobot`, `KDLController` and `KDLPlanner` classes of the same package on the chain `arm_base_link → arm_grasp_point`, reads the arm joints by name from `/platform/joint_states` (which also contains the wheels, in any order) and runs one control step for every joint state message, instead of the 100 ms timer of the original, which is too slow for torque control.
- **Inverse dynamics:** `KDLController::idCntr` computes `τ = M(q̈d + Kd·ė + Kp·e) + C + g`, sent to a `JointGroupEffortController`. With `Kp_joint = 100` and `Kd_joint = 20` the error follows `ë + 20ė + 100e = 0`: natural frequency 10 rad/s, critical damping. The controller manager runs at 500 Hz, the joint state rate, so that the torque loop is fast enough.
- **Cartesian trajectory:** a straight line from the current grasp point position to the goal, planned with `KDLPlanner::linear_traj_trapezoidal` (trapezoidal velocity profile, 2 s total, 0.5 s acceleration; 4 s and 1 s until phase 5, halved to speed up the mission: on the longest motion, about 0.6 m with the wall, 0.4 m/s and 0.8 m/s² at most). The orientation goes from the current to the goal one by a rotation about a fixed axis (axis-angle interpolation), `R_d(t) = R_i·Rot(r, s(t)·θ)`, with the same time law `s(t)` as the position, so that both start and stop together; the desired angular velocity is `ω_d = ṡ·θ·R_i·r`. The pose is converted into joint references by the closed-loop inverse kinematics of the velocity mode of the node, `q̇d = J⁺(q)·(ṗd + Kp·e_p; ω_d + Ko·e_o)` with `Kp = Ko = 10 s⁻¹`, computed on the measured configuration; `qd` is the integral of `q̇d` and `q̈d` its finite difference, and `idCntr` tracks `qd`, `q̇d`, `q̈d`. The time step is `traj_duration / trajectory_len` = 2 s / 1000 = 2 ms, one step per joint state message at 500 Hz: the two parameters must change together, otherwise the integration step no longer matches the real time between two messages.
- **Start delay:** the robot is spawned 0.3 m above the ground and falls about 17 cm when the simulation starts. A trajectory started at the same time is disturbed by the impact (errors of 30–50 mm in the tests), so the node holds the initial configuration for `start_delay = 2 s` before starting it.
- **Home pose:** `[0, -1.57, 1.57, -1.57, -1.57, 1.57]`, the spawn pose (`initial_value` in the `ros2_control` block); the node starts its joint references from the measured configuration, so the arm is held there without a jerk. Since phase 4 the parameter `initial_motion: false` skips the first motion of the course node: the node sets the time of the first trajectory to its end, so after `start_delay` it holds the home pose until a goal arrives, and the arm stays folded on the base while it navigates. The spawn pose of phase 2b, with the arm stretched upwards, is a singular configuration (smallest singular value of the Jacobian equal to 0), where the pseudoinverse cannot be used. The pose of phase 2c had the elbow bent and the camera looking forward; from phase 2d the wrist is turned so that the gripper and the camera look down, towards the grasp plate on top of the wall (smallest singular value 0.22).
- **Goals:** new goals arrive as goals of the action `/arm/move_arm` or on the topic `/arm/goal_pose` (`geometry_msgs/msg/Pose`, grasp point in `arm_base_link`); both go through the same checks (`check_goal`) and start the same motion (`start_motion`). A goal is rejected while the arm is moving, with a trajectory type other than `linear`, or farther than `max_reach = 0.80 m` from the arm base: the reach of the UR5e, 0.85 m, is the stretched-arm singularity, and a point out of reach drives the references into it.
- **Wall:** a box of 0.10 × 0.40 × 0.35 m and 1 kg, with a thin white grasp plate on top (visual only) carrying the ArUco marker that shows where, and how rotated, the gripper must touch it. It is the model `models/wall/` (`model.sdf`, `model.config`, texture), structured like the course model `arucotag`; the worlds include it with `<include><uri>model://wall</uri>`, giving its name and pose, and the robot launch adds `models/` to the Gazebo resource path. The name stays `wall`, the model looked for by the `DetachableJoint`, and its mass and inertia are read from `model.sdf` by the arm launch, for any world.
- **Worlds:** `worlds/wall.sdf` is the empty world of Gazebo Fortress with the wall 0.8 m ahead of the robot and turned by 20°, used for the arm alone. `worlds/arena.sdf` has the same systems and two rooms, walls 0.5 m high and 0.1 m thick: room A from x = −1 to 3.5 m, with the robot at the origin, and room B from 3.5 to 8 m, y from −2 to 2 m; the divider at x = 3.5 m has a door 1.4 m wide, closed by the wall turned by 20°. The Husky is 0.67 m wide: the gaps left beside the wall, about 0.5 m, are too narrow for it, while the open door leaves about 35 cm on each side. The walls are taller than the scan plane of the lidar (0.22 m).
- **Marker:** the texture of the course model `arucotag` (marker 201 of the original ArUco dictionary), on an 8 cm plane above the plate. The texture has no white margin, so it lies on a white plate 10 cm wide, against which its black border stands out. `marker_size` is the side of the black square, 0.08 m: with a wrong size every estimated distance is scaled by the same factor. The observation pose was 30 cm above the wall (at 15 cm the marker does not fit in the image); since phase 4 it is 40 cm, so that the marker stays in the image (about ±29 × ±22 cm on the wall) also when the laser alignment leaves the base up to 15 cm off its ideal pose, which at 30 cm puts the marker at the edge of the image. The marker is still about 90 pixels wide. In phase 5 the observation pose moved from x = 0.55 to 0.62 m: the camera is 7 cm behind the grasp point, so with the grasp point above the marker the marker was 7 cm ahead of the image centre, and in the first mission, with the base 10–15 cm farther than nominal, it was cut at the image edge. With the straight correction of the alignment (2 cm) and the grasp point 7 cm beyond the marker, the marker is in the middle of the image.
- **Detection:** `aruco_ros single` with the parameters of its `single.launch.py` (used in the course package `ros2_vision`), adapted to the wrist camera frame and topics, with `use_sim_time`. With `reference_frame: arm_base_link` the node looks up in TF the camera pose at the image time and publishes the marker pose directly in the frame of the arm goals.
- **Grasp node:** `aruco_grasp_node` keeps the latest marker pose and, for each goal of the action `/arm/grasp_step`, sends goals to the action `/arm/move_arm` of `ros2_kdl_node` (until phase 4, commands on the topic `/arm/vision_command` and goals on `/arm/goal_pose`). The pose of the wall arrives on the relative topic `wall_pose` (`PoseStamped` in `arm_base_link`), remapped by the launch file to `/aruco_single/pose`: a markerless detector publishing the same type will replace the marker without changes to the node. `approach` freezes the wall pose (close to the plate the marker is no longer visible) as a grasp frame (`KDL::Frame`): the centre of the plate and the gripper orientation given by `grasp_rotation`, which reduces the wall rotation to its yaw, since the top of the wall is horizontal, `Rz(ψ)·Ry(π)` (for a tilted wall it becomes `R_wall·Ry(π)`). Every pose of the sequence is the grasp frame moved back along the tool z axis (`backed_off`): above the plate for a gripper looking down, along the normal of the face for a tilted wall. Before descending, `grasp` compares a new detection with the frozen one and approaches again if the wall moved by more than 1 cm or 3°. `attach` is sent only if the gripper, measured through TF, has reached the grasp pose and is within 1 cm of the plate centre across the approach axis, 5 mm along it and 3° in rotation: the Gazebo joint attaches at any distance, so these checks stand in for the physics of a magnet. `lift`, `place` and `lower` require the wall to be attached; after `release` the arm moves up when the joint reports `detached`. A check that fails ends the step with its reason (`gripper off the plate (xy … mm …)`, `the arm is not at the approach pose`, …). Orientation errors are the angle of the relative rotation `R_aᵀ·R_b` (`GetRotAngle` of KDL), one number for the whole orientation, equal to the yaw error for a horizontal plate; conversions between messages, TF and KDL use `tf2_kdl`.
- **Gripper:** a plate of 2 cm on `arm_tool0` (`gripper.urdf.xacro`), with the frame `arm_grasp_point` at the centre of its outer face, the tip of the KDL chain. The grasp is magnetic, as in the MBZIRC 2020 papers: the Gazebo `DetachableJoint` system creates a fixed joint between the arm and the wall on `/arm/gripper/attach` and removes it on `/arm/gripper/detach`. In Gazebo the fixed links after the last arm joint are merged into `arm_wrist_3_link`, so that is the parent link of the joint. The system attaches the wall as soon as the robot is spawned, so the robot launch detaches it while the simulation is still paused.
- **Payload:** while the wall is held, the computed torque model must include it: with the wall missing from the model the wrist inertia is underestimated about 70 times and the arm oscillates slowly, with errors of about 10 mm. `KDLRobot::setPayload` adds the inertia of the wall to the last segment of the chain (the KDL dynamics solvers keep a reference to the chain, so they use it from the next step). `ros2_kdl_node` calls it when `/arm/gripper/state` reports `attached`, and removes the payload on `detached`. Mass, centre of mass (18 cm from the grasp point) and inertia are read by the launch file from the wall model `models/wall/model.sdf` (from `worlds/wall.sdf` before phase 4), so they are written in one place only; the inertia is diagonal because the gripper is aligned with the wall before the grasp.
- **Start without falling:** with zero torque between the spawn and the controller activation the arm would fall. Gazebo starts paused: the spawners load the controllers and wait for the first simulation step to activate them (`--switch-timeout`), `ros2_kdl_node` is ready and waiting for the first joint states, and the robot launch file starts the simulation 5 s after the spawn through the world control service. From the first step the arm receives the gravity compensation torques.
- **One controller manager:** `ign_ros2_control` is loaded once per Gazebo model and reads every `ros2_control` block of the URDF (the base one from Clearpath and the arm one from this package), so base and arm controllers share one `controller_manager` and one YAML file.
- **Sensors system:** the empty world of Gazebo Fortress does not load the `Sensors` system, which renders lidars and cameras, so the robot description loads it, as in the course iiwa example.
- **Front lidar:** a `gpu_lidar` mounted 12 cm ahead of Clearpath's `front_bumper_mount`, in front of the chassis and the wheels, with a 180° field of view, since the rear half would be blocked by the robot itself. Its scan plane is about 0.22 m above the ground, so the walls must be taller than that.
- **Wrist camera:** an `rgbd_camera` on `arm_tool0`, rotated so that its viewing direction (the camera x axis in Gazebo) coincides with the approach direction of the tool (the z axis of `arm_tool0`). The images are stamped with an optical frame (z forward, x right, y down), the ROS convention expected by `aruco_ros`. Field of view and resolution are those of the colour camera of an Intel RealSense D435.
- **Sensor frames:** `ignition_frame_id` sets the frame of the sensor messages to the URDF link, instead of Gazebo's scoped name, which does not exist in the ROS TF tree.
- **Mesh resolution:** Clearpath and UR meshes use `package://` URIs, so the launch file adds every package's `share/` folder to `IGN_GAZEBO_RESOURCE_PATH`, as `clearpath_gz` does.
- **Navigation package:** `husky_ur_navigation` follows the course package `ros2_fra2mo`: the same launch files, parameter files and RViz views, adapted to the frames and topics of the Husky (`odom`, `base_footprint`, `/platform/scan`, `/platform/odom`).
- **Navigation without a prior map:** `husky_navigation.launch.py` with `use_slam:=true` (also from `mission.launch.py`), as the course `fra2mo_explore.launch.py`, includes our SLAM launch (in a scoped group, since both declare an argument `rviz`) and `navigation_launch.py` of `nav2_bringup`, the Nav2 servers without `map_server` and AMCL, in place of `bringup_launch.py`; relay and RViz are common to the two branches. The argument is called `use_slam`, not `slam`: `bringup_launch.py` declares an argument `slam`, evaluated as a Python boolean (`not False`), and launch configurations reach the included launch files, so our `slam:=false` made it fail (`name 'false' is not defined`); rule: no argument with the name of a Nav2 argument in a launch file that includes Nav2. Nav2's own `slam:=True` is not used because it would start `slam_toolbox` with its own launch and parameters instead of `slam.yaml` of phase 4. `slam_toolbox` publishes `/map` and `map → odom` while the base moves, and Nav2 plans on the map that grows, also through unknown cells (`allow_unknown` of the planner). The `map` frame is born on the start pose of the base, so it coincides with the Gazebo world. The SLAM launch removes the wall only on request (`remove_wall`, true to build the static map). With the EKF the map of the two rooms comes out straight; in phase 4, with the wheel odometry alone, the same mapping had turned a room by 25°. At start the base may turn on the spot: a recovery of Nav2 (clear the costmaps, spin) while the map is still nearly empty. The global costmap is a rolling window of 24 × 24 m centred on the robot instead of the size of the map: with SLAM the map covers only what the lidar has seen, and in the `office` world the planner rejected the goal in room C (`The goal sent to the planner is off the global costmap`, 15 recoveries, goal aborted); outside the map the cells are unknown and the planner may cross them. Limit: goals within 12 m of the robot. SLAM and Nav2 must start together with a new simulation: relaunched on a simulation already running, the map is born on an odometry that has drifted, and the goal points to the wrong place (`failed to create plan`).
- **World never mapped:** `worlds/office.sdf`, same systems as the arena: room A with the robot and room C with the goal (7, 0) do not communicate, a closed storage room is between them, and the path goes through door A, a corridor to the north with a pillar to pass, and door C (doors 1.4 m wide); the movable wall closes door C, turned by 20° (yaw π/2 + 0.35). With `use_slam` and the wall removed, the base plans east through unknown space, sees the storage wall, replans to the north and reaches room C in about 14 s.
- **Mapping:** `slam_toolbox` with the course `slam.yaml`, run by `sync_slam_toolbox_node`, which processes every scan instead of skipping some when it falls behind. The wall is removed from the simulation by the SLAM launch (service `/world/arena/remove`), so that the static map stays valid after the wall has been taken away; the lidar sees it again during navigation. Compared with the course robot, the Husky has a 180° lidar instead of a 360° one and skid-steer rotations, which slip, and the arena has long walls without features: with the course values the scan matching turned a whole room by about 25°. Two parameters fixed it: `minimum_travel_distance` and `minimum_travel_heading` from 0.01 to 0.2, so that a new scan enters the graph only after 20 cm or 0.2 rad of motion and is matched against a larger overlap, and `ceres_loss_function: HuberLoss`, a robust loss that weighs less the wrong scan matches (suggested in the `slam_toolbox` issues for lidars with a limited field of view).
- **Localization:** AMCL (particle filter) on the saved map, with the course parameters: differential motion model (the skid steer is treated as a differential robot, as in the wheel controller), likelihood field laser model, initial pose `(0, 0, 0.087)`: the map is turned by about 5° with respect to the world, and the robot starts with that yaw in the map frame (with yaw 0, the scan does not match the map until the robot moves and AMCL updates, and the walls appear as obstacles). It publishes `map → odom`, which corrects the drift of the wheel odometry.
- **Odometry with an EKF (`robot_localization`):** as on Clearpath's Husky (`clearpath_control`: `localization.yaml`, `localization.launch.py`), `ekf_node` publishes `odom → base_link` and `/platform/odom/filtered`, started by the robot launch file. It is the local EKF of REP-105 (`world_frame: odom`): a continuous estimate without jumps, while AMCL keeps correcting it with `map → odom`. `two_d_mode` fixes z, roll and pitch on the flat floor. From the wheels it fuses only velocities: forward, lateral (always zero, the non-holonomic constraint used as a measurement) and yaw rate; from the IMU only the yaw rate of the gyroscope, as Clearpath does for the IMUs of its robots. Unlike Clearpath, it does not fuse the wheel pose: with the gyroscope, the wheel yaw, integrated and drifting with the slip, would pull the estimate against it. The weights are the covariances: 0.01 on the wheel yaw rate, while the IMU messages from the bridge have zero covariances, which `robot_localization` raises to 10⁻⁹; in both cases the gyroscope takes almost all the weight of the yaw rate. In a first test, after a few turns on the spot driven with the keyboard, the yaw of the EKF was 0.06° from the Gazebo ground truth, the one of the wheels alone 21°.
- **IMU:** a Gazebo `imu` sensor on `imu_link`, 10 cm above `base_link` on the vertical of the base centre, the axis of the rotations on the spot, with the axes of the base (structure of the `microstrain_imu` macro of `clearpath_sensors_description`), 100 Hz, Gaussian noise of the Gazebo IMU example (2·10⁻⁴ rad/s on the gyroscope, 1.7·10⁻² m/s² on the accelerometer). IMU sensors are computed by the `Imu` system of Gazebo, loaded with the robot like the `Sensors` system. Limit: the simulated gyroscope has no bias drift.
- **Ground truth:** the `OdometryPublisher` system of Gazebo publishes the true pose of the base on `/platform/ground_truth` (frame `world`, not in TF), only to measure the errors of the estimates.
- **Nav2:** the course `navigation.yaml` (NavFn planner, Regulated Pure Pursuit controller, velocity smoother), adapted to the Husky: the rectangular footprint of the base (0.99 × 0.67 m) instead of the 0.11 m radius of the course robot, `inflation_radius` 0.55 m, which keeps the path in the middle of the door, a local costmap of 4 × 4 m, goal tolerance and speeds below, goal tolerance 0.25 m (the fine positioning is done by the laser alignment), and `odom_topic` for the controller, which reads the measured velocity to limit its accelerations (`/platform/odom`, since phase 6 `/platform/odom/filtered`). `use_sim_time` is added to the behavior server, which did not have it.
- **Speed (phase 6):** the maximum of the Husky, 1.0 m/s and 1.0 rad/s (`control.yaml` of Clearpath), in the controller (`desired_linear_vel`) and in the velocity smoother (until phase 5: 0.3 m/s and 0.6 rad/s), with the controller at 10 Hz and the smoother at 20 Hz (it was 5 Hz: steps of 0.2 s). At full speed the base first took curves too wide and stopped near the walls: 444 warnings `RegulatedPurePursuitController detected collision ahead!` and 9 `Controller patience exceeded` in one run. The controller projects the current command (v, ω) up to 1 s ahead (`max_allowed_time_to_collision_up_to_carrot`) and stops if the footprint touches a lethal cell (`isCollisionImminent` in the Humble source). The fixes: `scale_velocities: True` in the smoother, so that when ω is limited v is scaled too and the curvature v/ω is kept (with `False` the robot followed a wider arc); `regulated_linear_scaling_min_radius` 1.2 m ≥ v_max/ω_max, so that below that radius v = v_max·r/r_min and the requested ω never exceeds its limit (in a curve v ≤ ω_max·r); angular acceleration 2.0 rad/s² (1.0 for Clearpath; our wheel controller has no acceleration limits), linear 1.0 m/s²; a shorter lookahead (0.6–1.2 m, 1.2 s), so that the curvature is computed on a point before the door and not beyond the curve; slowing down within 1.0 m of obstacles (`use_cost_regulated_linear_velocity_scaling`, with `inflation_cost_scaling_factor` equal to the one of the local costmap, 1.0, from which the controller rebuilds the distance); approach slowing from 1.0 m before the goal; the global costmap updated at 5 Hz and published at 2 Hz, because of the load of the 24 m window. After the fixes: 1 warning, no failure, room C reached in 14 s. The laser alignment stays at 0.25 m/s, where precision matters.
- **Command relay:** Nav2 publishes its velocity commands on `/cmd_vel`, while the base controller listens on `/platform/cmd_vel_unstamped`: `cmd_vel_relay.py` republishes them unchanged, since both are `geometry_msgs/Twist`.
- **Blocked passage:** `blocked_passage.py` sends the goal with `nav2_simple_commander`, as the course script `reach_goal.py`. When the lidar sees the wall in the door, the global costmap marks it and the planner cannot find a path; Nav2 then starts a recovery, and the field `number_of_recoveries` of the action feedback becomes positive. The node then cancels the goal, which stops the base before the spin and backup behaviors, and checks that the recovery is due to an obstacle: it reads the global costmap (`getGlobalCostmap`) and keeps the lethal cells (cost 254) that are free in the static map, with a tolerance of 15 cm around the mapped walls, retrying for 5 s because the first recovery clears the costmap. Their centroid is the obstacle; the node prints it with its distance and exits, and the base, stopped while heading to the door, has the wall in front of it for the laser alignment. Without new cells the recovery is reported as an error, not as a blocked passage. A first version also sent the base 1.2 m in front of the wall with Nav2; it was removed because the laser alignment reaches the wall from about 3 m by itself. Limits: several unknown obstacles would be averaged. Since phase 5 the navigation is the method `navigate`, which returns `reached`, `failed` or `blocked`, so that the coordinator can use it twice, before and after the removal of the wall.
- **Laser alignment:** `laser_align_node` (C++, with the structure of the publisher and subscriber nodes of the course package `ros2_package`) brings the base in front of the face of the wall, at 0.75 m from the base centre (wall centre at 0.80 m, as in the `wall` world), facing it, like the alignment of Basiri et al. (Fig. 9: go to the point, then turn to face the brick). Poses are `tf2::Transform` (rotation and translation): the scan points are computed in the lidar frame and moved by the lidar pose, the goal is a pose kept in `odom`, and the changes of frame are products with the base pose or its inverse; the yaw of the goal in the base frame is the yaw error (`tf2::getYaw`). The node reads its topics with relative names (`cmd_vel`, `scan`), remapped by the launch file, and every end of the goal goes through `end_goal`. At every scan (10 Hz), with the points in the base frame:
  - **wall segment:** the seed is the closest point in a cone of ±0.5 rad until the wall is first seen, then the point closest to the expected wall centre (within 20 cm), so that the wall is followed while the base turns instead of jumping to the edges of the door; the segment grows on both sides until two consecutive points are more than 10 cm apart (jump-distance segmentation);
  - **line of the face:** total least squares, centroid `c` and principal direction `φ = ½·atan2(2·Sxy, Sxx − Syy)` of the points, which minimizes the perpendicular distances and works also when the face is perpendicular to the base x axis (where `y = m·x + q` fails); normal `n = (−sin φ, cos φ)`, oriented from the base into the wall;
  - **goal kept in `odom`:** goal point `g = c − d·n` (d = `target_distance` of the action goal) and goal yaw `atan2(n_y, n_x)`, computed in the base frame and stored in the `odom` frame together with the wall centre, using the pose of the base from TF (`odom → base_footprint`); at every scan they are brought back into the current base frame. When the wall leaves the field of view of the lidar, which only sees ahead of itself and is 0.53 m ahead of the base centre, the base goes on towards the stored goal with the odometry; the goal is computed again from the scan as soon as the wall is visible (phase 5: before, a wall seen beside the base was lost and the base stopped);
  - **errors:** position error `|g|` and yaw error `e_ψ` in (−π, π], in the current base frame;
  - **control, in three phases:** to the point, `ω = K_w·α` towards it and `v = K_v·|g|·cos α` (only turning above 0.5 rad, backwards if the point is behind), 0.25 m/s and 0.3 rad/s at most; within 15 cm of the point, rotation on the spot with `ω = K_w·e_ψ` until 0.02 rad, moving again only if the base drifts more than 30 cm away (hysteresis); facing the wall, a straight motion `v = K_v·(d_face − d)` until the face is within 2 cm of the target distance (phase 5);
  - **safety:** goals closer than 0.75 m are rejected, and the alignment fails if the face comes closer than 0.60 m, the circumscribed radius of the footprint: the base may stop up to 15 cm before the point and then turns on the spot, so the face must stay beyond 0.60 m (with a goal at 0.70 m the base pushed the wall over);
  - **end:** success only with the wall in the current scan; failure if the wall is not seen for 2 s (`lost_timeout`) before its goal is known or at the end.

  The position tolerance is 15 cm because the base cannot move sideways: close to the point, a few centimetres of lateral error ask for large turns, which in the first tests turned the base away from the wall until the wall left the field of view of the lidar. The distance along the normal, instead, is corrected by moving straight, which an unicycle can do: the lateral error stays within 15 cm, inside the ±27 cm that the camera sees sideways from the observation pose. Limit: a wall seen across a corner (two faces in the scan) gives a wrong line, see [Roadmap](#roadmap).
- **Actions:** the interfaces are in the package `husky_ur_interfaces`, built like the course package `ros2_package_interfaces` (`rosidl_generate_interfaces`, plus `action_msgs`). Each action has a goal, a result sent once at the end and a feedback during the execution, and can be canceled; the client knows when the step is over and how it went, instead of waiting for a line in the log. The servers follow the ROS 2 tutorial "Writing an action server and client (C++)", without its execute thread: in `ros2_kdl_node` and `laser_align_node` the loop already exists (the control step at every joint state, the scan callback), so the goal callbacks only start the motion and the loop publishes the feedback and ends the goal (`succeed`, `abort` or `canceled`); all callbacks run in the single-threaded executor, one at a time, so no variable is shared between threads. `aruco_grasp_node` is both a server (`GraspStep`) and a client (`MoveArm`): the end of the arm motion ends the step, its feedback is forwarded, and a cancel is forwarded to `ros2_kdl_node`. Without a goal, `laser_align_node` publishes no command, so it does not fight with Nav2 on the base topic.
- **Mission coordinator:** `mission_coordinator.py` inherits from the class of `blocked_passage.py` (map, costmap check, `navigate`) and runs the mission as a sequence: each action goal is sent with `send_goal_async` and its result awaited with `spin_until_future_complete` and a timeout, the same mechanism `BasicNavigator` uses for Nav2. A step succeeds only with status `SUCCEEDED` and `success` true; after the timeout the goal is canceled. Only `approach` (marker detected a moment after the motion) and `grasp` (the wall moved, the step makes a new approach and ends with `success` false) are retried. The arm goes back to the observation pose before the base moves, and the costmaps are cleared, because the removed wall is still marked there. Basiri et al. coordinate their mission with a state machine (SMACH); here the sequence is written directly in Python. Its parameters are in `config/mission.yaml`, with the arm poses by name (`observation`, `travel`), each a position and an orientation as roll, pitch and yaw; the final goal is a launch argument. The check of the obstacle is the method `check_obstacle`: today the costmap against the static map, to be replaced by a classification with the camera in an unknown environment without changing the mission.
- **Mission launch:** `mission.launch.py` includes the two existing launch files. The simulation is included in a scoped `GroupAction`: in ROS 2 Humble the arguments of an included launch file stay set after it, and `husky_ur_kdl.launch.py` declares `params_file` (= `kdl_param.yaml`), the same name as the argument of `husky_navigation.launch.py`, so Nav2 was configured with the arm parameters and its controller failed (`No critics defined for FollowPath`); the parameter file of Nav2 is also passed explicitly. The navigation starts after `nav_delay` seconds (`TimerAction`), as it was started by hand once the simulation was running: started together, AMCL and the costmaps wait for scans and transforms that do not exist yet.

## Roadmap

- [x] Phase 0 — Development environment (Docker, Gazebo Fortress, dependencies)
- [x] Phase 1 — Robot model
  - [x] 1a — Husky base in Gazebo, driven through `ros2_control`
  - [x] 1b — UR5e arm mounted on the base, with a joint trajectory controller
  - [x] 1c — Sensors: front 2D lidar, wrist RGB-D camera
- [x] Phase 2 — Arm alone
  - [x] 2a — KDL classes of the course package in the workspace
  - [x] 2b — Arm torque control: KDL inverse dynamics holding the pose, paused start
  - [x] 2c — Cartesian trajectory with the course planner: straight line, CLIK, inverse dynamics tracking
  - [x] 2d — Grasp with a Gazebo detachable joint, Cartesian control of the orientation, wall in the dynamic model
- [x] Phase 3 — Arm vision: wall pose from ArUco marker, grasp sequence with checks
- [x] Phase 4 — Base
  - [x] 4.1 — Arena world, wall as a reusable model, world argument
  - [x] 4.2 — Map with `slam_toolbox`, without the wall; odometry calibration
  - [x] 4.3 — AMCL and Nav2 on the map
  - [x] 4.4 — Blocked passage: Nav2 recovery, obstacle checked in the costmap, base stopped
  - [x] 4.5 — Alignment with the lidar: line of the wall face, base in front of it and facing it, at the grasp distance
- [x] Phase 5 — Integration
  - [x] 5.1 — Package `husky_ur_interfaces` with the actions `MoveArm`, `AlignBase`, `GraspStep`
  - [x] 5.2 — `MoveArm` server in `ros2_kdl_node` (topic kept for goals by hand); motions of 2 s
  - [x] 5.3 — `AlignBase` server in `laser_align_node`; goal kept in `odom`, safety distance, straight correction of the distance
  - [x] 5.4 — `GraspStep` server in `aruco_grasp_node`, client of `MoveArm`
  - [x] 5.5 — Mission coordinator, with a timeout for each step and retries of approach and grasp
  - [x] 5.6 — Single configurable launch `mission.launch.py`
  - [ ] 5.7 — Success criteria measured over repeated missions (criteria defined; results file and script for N runs to be added)
- [ ] Phase 6 — Extensions and improvements:
  - [x] 6.0 — Code made ready for the extensions: poses and frame changes with `tf2`, orientations compared as rotations in the grasp, one function to end the goals in each action server, relative topics remapped in the launch files, generic wall pose input of the grasp node, mission parameters and named arm poses in YAML, replaceable obstacle check
  - [x] 6.1 — Odometry with `robot_localization`: simulated IMU, EKF fusing the wheel velocities and the gyroscope, `odom → base_link` from the EKF, Gazebo ground truth
  - measured evaluation of the localization against the Gazebo ground truth: rotation on the spot at several speeds, uncalibrated wheel separation multiplier (1.875), closed path in room A, whole mission; analysis script reading a `ros2 bag` (drift, yaw error, AMCL aligned to the world)
  - wider lidar field of view
  - [ ] 6.2 — Navigation in an unknown environment, without a prior map
    - [x] SLAM and Nav2 together (`husky_navigation.launch.py use_slam:=true`): goal in room B reached without the saved map, with the map built on the way (arena without the wall)
    - [x] a world never mapped, with a different layout (`office.sdf`): room C reached through a corridor
    - [x] maximum speed of the Husky (1.0 m/s), with the curvature of the commands kept
    - [ ] exploration towards the frontiers (`explore_lite`, as in the course), optional
    - [ ] mission in an unknown environment: blocked passage without a static map (wall recognized by lidar and camera), recoveries of Nav2 at start not taken as a blocked passage
  - robot on a ramp (a plane tilted by 10–15° in the arena, with the wall on it): EKF in 3D (`two_d_mode: false`, roll and pitch from the IMU, observable from gravity, and all the angular velocities); gravity vector of the arm dynamic model computed from the measured base orientation, g_arm = R_bᵀ·(0, 0, −9.81), in place of the fixed (0, 0, −9.81) of `KDLRobot`; grasp with the full wall orientation (`grasp_rotation` = R_wall·Ry(π), approach along the plate normal); errors measured against the Gazebo ground truth. Limit: navigation on uneven terrain needs a 3D lidar (ground removal, elevation mapping, 3D SLAM), since the scan plane of the 2D lidar tilts with the base
  - outdoor localization with GPS, as in Basiri et al.: dual EKF (local in `odom`, global in `map`) with `navsat_transform_node`, in place of AMCL, in an outdoor world with geographic coordinates; not in the indoor arena, where there is no GPS signal
  - markerless detection of the walls (depth camera or colour segmentation, as in Basiri et al.)
  - several obstacles told apart by clustering, with the position found in the costmap passed to the laser alignment
  - laser alignment with the wall seen across a corner (two faces in the scan, e.g. wall turned by 90 degrees): split of the segment at the point farthest from the chord (split step of split-and-merge, Nguyen et al. 2005), line fitted to the longest piece
  - `twist_mux` to choose among several command sources of the base (teleop, Nav2, alignment)
  - multiple walls (one `DetachableJoint` per wall, `aruco_ros marker_publisher` for several markers), transport to a deposit area
  - grasp verification: contact detection (Gazebo contact sensor on the gripper, or external torque estimated from the commanded torques and the model) and a check after lifting that the wall rose with the gripper (gravity torques or depth camera), with retry on failure
  - walls tilted on a ramp or lying on the ground: full marker orientation, approach along the marker normal, one marker per face, centre of mass of the payload computed for the grasped face
  - moving walls: target updated during the approach (position-based visual servoing) instead of a check before the descent
  - filtering of the marker pose over several detections; unknown payload estimated after the grasp (payload identification) instead of read from the world file
  - duration of each arm motion from its length and a maximum speed, instead of a fixed duration; settling phase at the end of a motion, with the result sent when the measured error is below a threshold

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

### Phase 2d — Grasp

- **new** `worlds/wall.sdf`: empty world with one wall to remove
- **mod.** `CMakeLists.txt`: installs the `worlds` folder
- **new** `urdf/gripper.urdf.xacro`: gripper plate, grasp point, Gazebo DetachableJoint
- **mod.** `urdf/husky_ur.urdf.xacro`: added the gripper to the arm
- **mod.** `urdf/arm.ros2_control.xacro`: spawn pose with the gripper looking down
- **mod.** `launch/gazebo.launch.py`: wall world, gripper bridge, gripper released before the start
- **mod.** `src/husky_ur_control/src/ros2_kdl_node.cpp`: pose goals on a topic, orientation control, payload of the held object
- **mod.** `src/husky_ur_control/include/kdl_robot.h`, `src/kdl_robot.cpp`: payload at the tip of the chain
- **mod.** `src/husky_ur_control/launch/husky_ur_kdl.launch.py`: wall payload read from the world file
- **mod.** `src/husky_ur_control/config/kdl_param.yaml`: grasp point as chain tip, first goal above the wall, orientation gain, reach
- **mod.** `src/husky_ur_control/CMakeLists.txt`, `package.xml`: `geometry_msgs` dependency
- **mod.** `README.md`: grasp sequence, gripper, payload, new topics

### Phase 3 — Arm vision

- **new** `worlds/textures/aruco-201.png`: marker texture of the course model `arucotag`
- **mod.** `worlds/wall.sdf`: white grasp plate and ArUco marker on top of the wall
- **mod.** `src/husky_ur_control/config/kdl_param.yaml`: observation pose as first goal, parameters of the grasp node
- **mod.** `src/husky_ur_control/launch/husky_ur_kdl.launch.py`: ArUco detector and grasp node
- **new** `src/husky_ur_control/src/aruco_grasp_node.cpp`: grasp sequence from the marker pose, with checks
- **mod.** `src/husky_ur_control/src/ros2_kdl_node.cpp`: one line at the start and one at the end of each motion, with the error statistics
- **mod.** `src/husky_ur_control/CMakeLists.txt`, `package.xml`: grasp node, `tf2`, `tf2_ros` and `aruco_ros` dependencies
- **mod.** `README.md`: marker, detection, grasp node, extensions

### Phase 4 — Base

- **new** `models/wall/model.config`, `model.sdf`: the wall as a reusable model
- **moved** `worlds/textures/aruco-201.png` → `models/wall/textures/`: texture of the wall model
- **mod.** `worlds/wall.sdf`: world named `wall`, wall included as a model
- **new** `worlds/arena.sdf`: two rooms with a door closed by the wall
- **mod.** `CMakeLists.txt`: installs the `models` folder
- **mod.** `launch/gazebo.launch.py`: `world` argument, models in the resource path
- **mod.** `config/controllers.yaml`: calibrated wheel separation multiplier
- **mod.** `src/husky_ur_control/launch/husky_ur_kdl.launch.py`: wall payload read from the wall model
- **new** `src/husky_ur_navigation/`: navigation package (`package.xml`, `CMakeLists.txt`)
- **new** `config/slam.yaml`, `launch/husky_slam.launch.py`, `rviz/slam_view.rviz`: SLAM of the arena
- **new** `maps/arena.pgm`, `arena.yaml`: map of the arena
- **new** `config/navigation.yaml`, `launch/husky_navigation.launch.py`, `rviz/navigation.rviz`: AMCL and Nav2
- **new** `scripts/cmd_vel_relay.py`: relay of the Nav2 commands
- **new** `scripts/blocked_passage.py`: goal with detection of the blocked passage
- **new** `src/laser_align_node.cpp`: alignment with the lidar
- **mod.** `src/husky_ur_control/src/ros2_kdl_node.cpp`: parameter `initial_motion`, first motion optional
- **mod.** `src/husky_ur_control/config/kdl_param.yaml`: no first motion, observation pose at 40 cm
- **mod.** `docker_scripts/Dockerfile`, `docker_run_container.sh`, `docker_connect.sh`: coloured prompt in the container
- **mod.** `README.md`: navigation, code origin

### Phase 5 — Integration

- **new** `src/husky_ur_interfaces/`: package of the actions (`package.xml`, `CMakeLists.txt`, `action/MoveArm.action`, `AlignBase.action`, `GraspStep.action`)
- **mod.** `src/husky_ur_control/src/ros2_kdl_node.cpp`: action server `MoveArm`
- **mod.** `src/husky_ur_control/src/aruco_grasp_node.cpp`: action server `GraspStep`, client of `MoveArm`, topic commands removed
- **mod.** `src/husky_ur_control/config/kdl_param.yaml`: motions of 2 s
- **mod.** `src/husky_ur_control/CMakeLists.txt`, `package.xml`: `rclcpp_action` and `husky_ur_interfaces` dependencies
- **mod.** `src/husky_ur_navigation/src/laser_align_node.cpp`: action server `AlignBase`, goal kept in `odom`, safety distance, straight correction
- **mod.** `src/husky_ur_navigation/scripts/blocked_passage.py`: navigation as a method, node name as argument
- **new** `src/husky_ur_navigation/scripts/mission_coordinator.py`: mission coordinator
- **new** `src/husky_ur_navigation/launch/mission.launch.py`: single launch of the mission
- **mod.** `src/husky_ur_navigation/launch/husky_navigation.launch.py`: `rviz` argument
- **mod.** `src/husky_ur_navigation/CMakeLists.txt`, `package.xml`: actions, coordinator, `husky_ur_control` dependency
- **mod.** `README.md`: actions, mission, roadmap

### Phase 6.0 — Code ready for the extensions

- **mod.** `src/husky_ur_navigation/src/laser_align_node.cpp`: poses as `tf2::Transform`, `lookup_pose`, `end_goal`, relative topics, base frame parameter
- **mod.** `src/husky_ur_control/src/aruco_grasp_node.cpp`: grasp frame and rotation comparisons, `finish_step` for every end, input `wall_pose`
- **mod.** `src/husky_ur_control/src/ros2_kdl_node.cpp`: `end_motion`
- **mod.** `src/husky_ur_control/launch/husky_ur_kdl.launch.py`, `src/husky_ur_navigation/launch/mission.launch.py`: remappings, mission parameter file
- **new** `src/husky_ur_navigation/config/mission.yaml`: parameters of the coordinator, arm poses by name
- **mod.** `src/husky_ur_navigation/scripts/mission_coordinator.py`: named arm poses, `check_obstacle`
- **mod.** `src/husky_ur_navigation/scripts/blocked_passage.py`: `check_obstacle` in place of `find_obstacle`
- **mod.** `CMakeLists.txt`, `package.xml` of both packages: `tf2_geometry_msgs`, `tf2_kdl`
- **mod.** `README.md`: design notes, roadmap

### Phase 6.2 — Navigation without a prior map (in progress)

- **mod.** `src/husky_ur_navigation/launch/husky_navigation.launch.py`: argument `use_slam`, saved map and AMCL or SLAM and Nav2 (a separate `husky_slam_navigation.launch.py` was merged into it)
- **mod.** `src/husky_ur_navigation/launch/mission.launch.py`: arguments `use_slam`, `remove_wall`; coordinator only with the saved map
- **mod.** `src/husky_ur_navigation/config/navigation.yaml`: global costmap as a rolling window, maximum speed of the Husky with the curvature fixes, filtered odometry for the controller
- **new** `src/husky_ur_description/worlds/office.sdf`: world never mapped
- **mod.** `src/husky_ur_navigation/launch/husky_slam.launch.py`: arguments `remove_wall`, `rviz`
- **mod.** `src/husky_ur_navigation/config/slam.yaml`: comment on the odom frame
- **mod.** `src/husky_ur_navigation/src/laser_align_node.cpp`: duplicate `check_lost` of phase 6.0 removed (that commit did not compile)

### Phase 6.1 — Odometry with robot_localization

- **mod.** `urdf/sensors.urdf.xacro`: IMU of the base, Gazebo `Imu` system, ground truth (`OdometryPublisher`)
- **mod.** `urdf/husky_ur.urdf.xacro`: IMU on `base_link`
- **new** `config/localization.yaml`: EKF of `robot_localization`
- **mod.** `config/controllers.yaml`: covariances of the wheel odometry, `odom → base_link` no longer published by the controller
- **mod.** `launch/gazebo.launch.py`: bridge of the IMU and of the ground truth, EKF node
- **mod.** `package.xml`: `robot_localization`
- **mod.** `src/husky_ur_navigation/config/navigation.yaml`: Nav2 reads the filtered odometry
- **mod.** `README.md`: odometry, IMU, ground truth, roadmap

## Credits

- The Docker scripts in `docker_scripts/` come from the course repository [RoboticsLab2026/ros2_docker_scripts](https://github.com/RoboticsLab2026/ros2_docker_scripts). Changes made for this project:
  - **`Dockerfile`:** added a separate block with the project dependencies (Clearpath Husky description and simulator, UR description, KDL, Nav2, slam_toolbox, aruco_ros, image tools, keyboard teleop). The original blocks are unchanged.
  - **`docker_run_container.sh`:** added `--gpus all` and the NVIDIA environment variables to the `docker run` command, to render Gazebo on the NVIDIA GPU of a hybrid-graphics laptop (PRIME offload); arguments after the third one are passed to `docker run` as the command to execute in the container (`"${@:4}"`), which `start.sh` uses to build the workspace at startup. With three arguments the script behaves as the original.
  - **`docker_connect.sh`, `docker_run_container.sh`, `Dockerfile`:** `TERM=xterm-256color` for the terminals of the container and a coloured prompt (`PS1`) in its `.bashrc`, to tell the container shell from the host one.
  - `start.sh` and `connect.sh` are new wrappers around the course scripts; `start.sh` computes the path of `src/` relative to the home directory, as `docker_run_container.sh` expects.
- The launch file follows the structure of `iiwa.launch.py` in the course package [RoboticsLab2026/ros2_sensors_and_actuators](https://github.com/RoboticsLab2026/ros2_sensors_and_actuators), and the arm trajectory controller parameters of phase 1b followed its `iiwa_controllers.yaml`.
- `husky_ur_control/include/` and `src/kdl_robot.cpp`, `src/kdl_control.cpp`, `src/kdl_planner.cpp` come from the course package `ros2_kdl_package` (RoboticsLab2026). Changes: `KDLRobot` builds the chain between two links given by name (the original takes the tree root and its second-last segment, which for this robot is not the arm), two Jacobians in `KDLRobot::update` are sized on the number of joints instead of 7, and the new method `setPayload` adds the inertia of a held object to the last segment of the chain.
- `husky_ur_control/src/ros2_kdl_node.cpp` is `ros2_kdl_node.cpp` of the same package. The position and velocity modes are unchanged; the changes are:
  - new parameters: chain links, arm joint names, inverse dynamics gains, start delay;
  - KDL chain between named links; UR5e joint limits and 6 commands instead of 7;
  - joint states read by name from `/platform/joint_states`, with one control step for every message instead of the 100 ms timer;
  - the "no data received" message printed once (the simulation starts paused);
  - the line starts from the current position of the chain tip, without the original offset;
  - effort mode: the CLIK of the velocity mode gives `q̇d`, integrated to `qd` and differentiated to `q̈d`, tracked with `KDLController::idCntr` (the original sends a test sinusoid), also after the end of the trajectory; the controller is a member instead of a local variable of the constructor;
  - the KDL model is updated with the latest measurement before the command is computed;
  - the initial configuration is held for `start_delay` before the trajectory starts;
  - new goal poses from the topic `/arm/goal_pose`, with checks on the trajectory type, on the motion in progress and on the reach;
  - the orientation follows an axis-angle interpolation with the time law of the position, with feed-forward angular velocity and the gain `Ko` on the orientation error (the original keeps the initial orientation, without gain);
  - the payload of the held object is added to the KDL model, and removed, following `/arm/gripper/state`;
  - instead of the error norm at every step, one line at the start and one at the end of each motion, with mean, maximum and final position and orientation errors.
  - the parameter `initial_motion` (phase 4): with `false` the first motion is skipped and the arm holds its home pose until a goal arrives;
  - the action server `MoveArm` (phase 5), with the checks of the topic goals moved to `check_goal` and the planning to `start_motion`, feedback every 50 control steps and the result at the end of the motion; both ends of the goal in `end_motion` (phase 6.0).
- `husky_ur_control/launch/husky_ur_kdl.launch.py` follows `iiwa_kdl.launch.py` of the same package: it includes the robot launch of this project instead of `iiwa.launch.py` (so the `OpaqueFunction` that computes its arguments is not needed), accepts only the `effort` command interface and sets `use_sim_time`. `config/kdl_param.yaml` has the same name and structure as the course one. `CMakeLists.txt` is the course one without the `ros2_kdl_node_example` target; `package.xml` keeps the course dependencies, with `husky_ur_description` in place of `iiwa_bringup`.
- `worlds/wall.sdf` and `worlds/arena.sdf` start from the empty world of Gazebo Fortress (`empty.sdf`). The `DetachableJoint` configuration follows the Gazebo example `detachable_joint.sdf`. The marker texture `aruco-201.png` and its material come from the model `arucotag` of the course repository `ros2_iiwa`.
- The ArUco detector is `aruco_ros` (PAL Robotics), with the parameters of its `single.launch.py`, as in the course package `ros2_vision`. `aruco_grasp_node.cpp` is new, written in the style of the course node.
- The Husky model and its controller parameters come from Clearpath Robotics' `clearpath_platform_description` and `clearpath_control` packages; the UR5e model comes from Universal Robots' `ur_description`.
- The odometry of the base (phase 6) is the EKF of `robot_localization` (T. Moore, cited by Basiri et al. for their localization), configured from `localization.yaml` and started as in `localization.launch.py` of Clearpath's `clearpath_control`; the IMU follows the `microstrain_imu` macro of `clearpath_sensors_description`; the ground truth is the `OdometryPublisher` system of Gazebo.
- The navigation package follows the course package `ros2_fra2mo` (RoboticsLab2026): `config/slam.yaml`, `config/navigation.yaml`, `rviz/slam_view.rviz` and `rviz/navigation.rviz` are its files, with the changes listed in the design notes; `husky_slam.launch.py` and `husky_navigation.launch.py` are `fra2mo_slam.launch.py` and `fra2mo_navigation.launch.py` with our package, the `world` argument and the removal of the wall (SLAM), the map of the arena and the command relay (navigation). `blocked_passage.py` starts from its script `reach_goal.py` (originally a `nav2_simple_commander` example by Samsung Research America, Apache 2.0).
- Mapping, localization and navigation use `slam_toolbox` (Steve Macenski), `nav2_map_server`, `nav2_amcl` and the other Nav2 servers started by `nav2_bringup`, and `nav2_simple_commander`.
- `laser_align_node.cpp` follows the structure of `publisher_member_function.cpp` and `subscriber_member_function.cpp` of the course package `ros2_package`. The jump-distance segmentation is the method of the package `laser_segmentation` (A. J. Tudela), not its code; the line of the face is a standard total least squares fit (principal direction of the points); the alignment of the base with the laser before the grasp, going to the point and then turning to face the wall, follows Basiri et al., one of the suggested papers.
- The action package `husky_ur_interfaces` follows the course package `ros2_package_interfaces` (RoboticsLab2026), with `.action` files as in the ROS 2 tutorial "Creating an action". The action servers in `ros2_kdl_node.cpp`, `laser_align_node.cpp` and `aruco_grasp_node.cpp`, the action client in `aruco_grasp_node.cpp` and the clients in `mission_coordinator.py` follow the ROS 2 Humble tutorials "Writing an action server and client" (C++ and Python).
- `mission_coordinator.py` inherits from `blocked_passage.py` (from `reach_goal.py` of `ros2_fra2mo`); `mission.launch.py` follows `husky_navigation.launch.py` (from `fra2mo_navigation.launch.py`), with `GroupAction`, `TimerAction` and `IfCondition` of the ROS 2 `launch` package.

## Code origin

Where each file of the repository comes from. **Course**: a repository of the course (RoboticsLab2026). **Library**: an external ROS or Gazebo package. **New**: written for this project, with the help of the AI assistant (see [Use of AI tools](#use-of-ai-tools)).

| File | Origin | Notes |
| --- | --- | --- |
| `docker_scripts/Dockerfile` | Course (`ros2_docker_scripts`) | added the project dependencies and the coloured prompt |
| `docker_scripts/docker_build_image.sh` | Course (`ros2_docker_scripts`) | unchanged |
| `docker_scripts/docker_run_container.sh` | Course (`ros2_docker_scripts`) | GPU options, command as extra argument, `TERM` |
| `docker_scripts/docker_connect.sh` | Course (`ros2_docker_scripts`) | `TERM` for the coloured prompt |
| `start.sh`, `connect.sh` | New | wrappers around the course scripts |
| `husky_ur_description/urdf/husky_ur.urdf.xacro` | New, with Library macros | includes the `a200` macro (Clearpath `clearpath_platform_description`) and `ur_robot` (Universal Robots `ur_description`) |
| `husky_ur_description/urdf/arm.ros2_control.xacro` | New | `ros2_control` block of the arm, written here instead of the one generated by the UR macro |
| `husky_ur_description/urdf/sensors.urdf.xacro` | New | `Sensors` system loaded as in the course `iiwa` example; IMU in the form of `microstrain_imu` (Clearpath `clearpath_sensors_description`), noise of the Gazebo IMU example |
| `husky_ur_description/config/localization.yaml` | Library | from `localization.yaml` of Clearpath `clearpath_control` for the A200, with the IMU yaw rate as in `clearpath_generator_common` and only the wheel velocities |
| `husky_ur_description/urdf/gripper.urdf.xacro` | New, from a Library example | `DetachableJoint` configured as in the Gazebo example `detachable_joint.sdf` |
| `husky_ur_description/config/controllers.yaml` | Library + Course | base parameters from Clearpath `clearpath_control` (multiplier calibrated); arm controller first written after the course `iiwa_controllers.yaml` |
| `husky_ur_description/launch/gazebo.launch.py` | Course (`ros2_sensors_and_actuators`) | structure of `iiwa.launch.py`; resource path as in Clearpath `clearpath_gz`; paused start, gripper release, world argument are new |
| `husky_ur_description/worlds/wall.sdf`, `arena.sdf` | Library | start from `empty.sdf` of Gazebo Fortress; walls and rooms are new |
| `husky_ur_description/models/wall/` | New + Course | model in the form of the course model `arucotag`; texture `aruco-201.png` from `arucotag` (`ros2_iiwa`) |
| `husky_ur_control/include/*.h`, `src/kdl_robot.cpp`, `src/kdl_control.cpp`, `src/kdl_planner.cpp` | Course (`ros2_kdl_package`) | `kdl_control` and `kdl_planner` unchanged; `kdl_robot`: chain between named links, Jacobian sizes, `setPayload` |
| `husky_ur_control/src/ros2_kdl_node.cpp` | Course (`ros2_kdl_package`) | changes listed in [Credits](#credits) |
| `husky_ur_control/src/aruco_grasp_node.cpp` | New | in the style of the course node; action server and client from the ROS 2 tutorial (Library documentation); conversions with `tf2_kdl` |
| `husky_ur_interfaces/` | Course (`ros2_package_interfaces`) | same `package.xml` and `CMakeLists.txt`; `.action` files as in the ROS 2 tutorial "Creating an action" |
| `husky_ur_control/launch/husky_ur_kdl.launch.py` | Course (`ros2_kdl_package`) | from `iiwa_kdl.launch.py`; `aruco_ros` parameters from its `single.launch.py` (Library, as in the course package `ros2_vision`); `payload_from_sdf` is new |
| `husky_ur_control/config/kdl_param.yaml`, `CMakeLists.txt`, `package.xml` | Course (`ros2_kdl_package`) | same structure; new parameters and dependencies |
| `husky_ur_navigation/config/slam.yaml` | Course (`ros2_fra2mo`) | Husky frames and topic, `HuberLoss`, minimum travel 0.2 |
| `husky_ur_navigation/config/navigation.yaml` | Course (`ros2_fra2mo`) | Husky frames and topics, footprint, inflation, slow rotations, tolerances |
| `husky_ur_navigation/launch/husky_slam.launch.py` | Course (`ros2_fra2mo`) | from `fra2mo_slam.launch.py`; synchronous node, `world` argument and removal of the wall are new |
| `husky_ur_navigation/launch/husky_navigation.launch.py` | Course (`ros2_fra2mo`) | from `fra2mo_navigation.launch.py` (saved map) and `fra2mo_explore.launch.py` (SLAM and Nav2); map of the arena, command relay and the `use_slam` choice are new |
| `husky_ur_description/worlds/office.sdf` | Library | from `empty.sdf` of Gazebo Fortress, like the arena; rooms and corridor are new |
| `husky_ur_navigation/rviz/slam_view.rviz`, `navigation.rviz` | Course (`ros2_fra2mo`) | scan topic of the Husky |
| `husky_ur_navigation/maps/arena.pgm`, `arena.yaml` | Generated | built with `slam_toolbox` and saved with `map_saver_cli` |
| `husky_ur_navigation/scripts/cmd_vel_relay.py` | New | standard `rclpy` publisher and subscriber |
| `husky_ur_navigation/scripts/blocked_passage.py` | Course (`ros2_fra2mo`) | from `reach_goal.py` (a `nav2_simple_commander` example by Samsung Research America); detection of the blocked passage and obstacle check in the costmap are new |
| `husky_ur_navigation/src/laser_align_node.cpp` | New, on a Course template | structure of the `ros2_package` publisher and subscriber; segmentation method of `laser_segmentation` (idea, not code); line fit by total least squares (standard method); alignment from Basiri et al. (idea); action server from the ROS 2 tutorial; poses with `tf2` (`tf2_geometry_msgs`) |
| `husky_ur_navigation/scripts/mission_coordinator.py` | New, on Course code | inherits from `blocked_passage.py` (`reach_goal.py`); action clients from the ROS 2 tutorial (Python); quaternion from roll, pitch, yaw with the standard formula |
| `husky_ur_navigation/config/mission.yaml` | New | in the form of the course parameter files |
| `husky_ur_navigation/launch/mission.launch.py` | Course (`ros2_fra2mo`) | structure of `fra2mo_navigation.launch.py`; scoped group, delay and conditions from the `launch` package |
| `husky_ur_navigation/CMakeLists.txt`, `package.xml` | Course | in the form of `ros2_fra2mo` and `ros2_package` |

## Use of AI tools

This project was developed with the help of Claude (Anthropic) as an assistant, used for searching packages and reference repositories, reading the suggested papers, discussing the system architecture, proposing code changes and configuration, writing the new nodes (marked **New** in [Code origin](#code-origin)), analysing the maps and the odometry measurements, diagnosing the failures of the tests from their logs and images, testing changes in throwaway containers, and drafting the documentation. The author inserted every change in the repository, ran the tests in the simulation and reviewed the code.

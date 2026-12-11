import os
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler,
                            SetEnvironmentVariable)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def walls_of(world_file):
    """Names of the walls to remove in a world: the included models called wall_1, wall_2, ..."""
    names = [include.findtext('name', '') for include in ET.parse(world_file).getroot().iter('include')]
    return [name for name in names if name.startswith('wall_')]


def generate_launch_description():

    pkg_share = get_package_share_directory('husky_ur_description')
    declared_arguments = [
        # World file worlds/<world>.sdf; the world inside the file has the same name
        DeclareLaunchArgument('world', default_value='arena',
                              description='World: arena (navigation) or wall (arm only)'),
        # No '-r': Gazebo starts paused, start_simulation.py starts it once the controllers are ready
        DeclareLaunchArgument('gz_args',
                              default_value=['-v 1 ', PathJoinSubstitution(
                                  [pkg_share, 'worlds', [LaunchConfiguration('world'), '.sdf']])],
                              description='Arguments for gz_sim'),
    ]
    # The gripper has one joint for each wall of the world: the actions that depend on the world are created when
    # its name is known (OpaqueFunction)
    return LaunchDescription(declared_arguments + [OpaqueFunction(function=launch_setup, args=[pkg_share])])


def launch_setup(context, pkg_share):

    world = LaunchConfiguration('world').perform(context)
    walls = walls_of(os.path.join(pkg_share, 'worlds', world + '.sdf'))

    xacro_file = os.path.join(pkg_share, 'urdf', 'husky_ur.urdf.xacro')
    
    # value_type=str: the xacro output is passed as a plain string, not parsed as YAML
    robot_description = {
        'robot_description': ParameterValue(Command(['xacro ', xacro_file, ' walls:="', ' '.join(walls), '"']), value_type=str)
    }

    # The Clearpath meshes use package:// URIs: Gazebo finds them only if every
    # package's share/ folder is in its resource path (same approach as clearpath_gz)
    share_paths = [os.path.join(p, 'share') for p in os.environ['AMENT_PREFIX_PATH'].split(':')]
    # Models of this package (the wall), included in the worlds as model://<name>
    share_paths.append(os.path.join(pkg_share, 'models'))
    gz_resource_path = SetEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', ':'.join(share_paths))

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='both',
        parameters=[robot_description, {'use_sim_time': True}],
        # The Clearpath plugin publishes the joint states on /platform/joint_states
        remappings=[('joint_states', '/platform/joint_states')],
    )

    gazebo_ignition = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])]),
        launch_arguments={'gz_args': LaunchConfiguration('gz_args')}.items(),
    )

    gz_spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=['-topic', 'robot_description',
                   '-name', 'husky_ur',
                   '-z', '0.3',
                   '-allow_renaming', 'true'],
    )

    # Simulated clock from Gazebo to ROS, needed by every node with use_sim_time
    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock'],
        output='screen',
    )

    # Sensor data from Gazebo to ROS ('[' = one direction only, Gazebo -> ROS)
    sensors_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/platform/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan',
            '/arm/camera/image@sensor_msgs/msg/Image[ignition.msgs.Image',
            '/arm/camera/depth_image@sensor_msgs/msg/Image[ignition.msgs.Image',
            '/arm/camera/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo',
            '/platform/imu@sensor_msgs/msg/Imu[ignition.msgs.IMU',
            '/platform/ground_truth@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
        ],
        output='screen',
    )

    # Gripper: for each wall, attach and detach requests ROS -> Gazebo (']'), joint state and true pose of the wall
    # Gazebo -> ROS ('['); magnet_gripper.py chooses the wall under the gripper
    gripper_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[topic for wall in walls for topic in (
            f'/arm/gripper/{wall}/attach@std_msgs/msg/Empty]ignition.msgs.Empty',
            f'/arm/gripper/{wall}/detach@std_msgs/msg/Empty]ignition.msgs.Empty',
            f'/arm/gripper/{wall}/state@std_msgs/msg/String[ignition.msgs.StringMsg',
            f'/model/{wall}/pose@geometry_msgs/msg/Pose[ignition.msgs.Pose')],
        output='screen',
    )
    magnet_gripper = Node(
        package='husky_ur_description',
        executable='magnet_gripper.py',
        parameters=[{'use_sim_time': True, 'walls': walls}],
        output='screen',
    )

    # EKF of robot_localization (as localization.launch.py of clearpath_control): wheel odometry and IMU gyroscope,
    # publishes odom -> base_link in place of the wheel controller
    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_node',
        output='screen',
        parameters=[os.path.join(pkg_share, 'config', 'localization.yaml')],
        remappings=[('odometry/filtered', '/platform/odom/filtered')],
    )

    # Velocity commands of the base: Nav2, laser alignment and keyboard on their own topics, the one with the highest
    # priority to the wheel controller (config/twist_mux.yaml)
    twist_mux = Node(
        package='twist_mux',
        executable='twist_mux',
        parameters=[os.path.join(pkg_share, 'config', 'twist_mux.yaml')],
        remappings=[('cmd_vel_out', '/platform/cmd_vel_unstamped')],
        output='screen',
    )

    # Once the robot is in Gazebo: controllers configured, walls detached from the gripper, then the simulation starts
    start_simulation = Node(
        package='husky_ur_description',
        executable='start_simulation.py',
        parameters=[{'world': world, 'walls': walls,
                     'controllers': ['joint_state_broadcaster', 'platform_velocity_controller',
                                     'arm_effort_controller']}],
        output='screen',
    )
    start_after_spawn = RegisterEventHandler(
        event_handler=OnProcessExit(target_action=gz_spawn_entity, on_exit=[start_simulation]))

    return [
        gz_resource_path,
        robot_state_publisher_node,
        gazebo_ignition,
        gz_spawn_entity,
        clock_bridge,
        sensors_bridge,
        gripper_bridge,
        magnet_gripper,
        ekf_node,
        twist_mux,
        start_after_spawn,
    ]

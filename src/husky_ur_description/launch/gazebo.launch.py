import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            RegisterEventHandler, SetEnvironmentVariable, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare




def generate_launch_description():
    declared_arguments = [
        # No '-r': Gazebo starts paused, it is started below once the controllers are ready
        DeclareLaunchArgument('gz_args', default_value='-v 1 empty.sdf',
                              description='Arguments for gz_sim'),
    ]

    pkg_share = get_package_share_directory('husky_ur_description')
    xacro_file = os.path.join(pkg_share, 'urdf', 'husky_ur.urdf.xacro')

    # value_type=str: the xacro output is passed as a plain string, not parsed as YAML
    robot_description = {
        'robot_description': ParameterValue(Command(['xacro ', xacro_file]), value_type=str)
    }

    # The Clearpath meshes use package:// URIs: Gazebo finds them only if every
    # package's share/ folder is in its resource path (same approach as clearpath_gz)
    share_paths = [os.path.join(p, 'share') for p in os.environ['AMENT_PREFIX_PATH'].split(':')]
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
        ],
        output='screen',
    )



    # The simulation is paused: activation waits for the first simulation step,
    # so the spawners get a longer switch timeout
    def spawner(controller):
        return Node(
            package='controller_manager',
            executable='spawner',
            arguments=[controller, '--controller-manager', '/controller_manager',
                       '--switch-timeout', '20', '--service-call-timeout', '30'],
        )

    # Arm inverse dynamics control (KDL), parameters from husky_ur_control/config
    arm_control_node = Node(
        package='husky_ur_control',
        executable='arm_control_node',
        output='screen',
        parameters=[robot_description,
                    os.path.join(get_package_share_directory('husky_ur_control'),
                                 'config', 'arm_control.yaml'),
                    {'use_sim_time': True}],
    )

    # Start the simulation
    unpause_simulation = ExecuteProcess(
        cmd=['ign', 'service', '-s', '/world/empty/control',
             '--reqtype', 'ignition.msgs.WorldControl',
             '--reptype', 'ignition.msgs.Boolean',
             '--timeout', '3000', '--req', 'pause: false'],
        output='screen',
    )

    # After the spawn: controllers and arm control node; 5 s later
    # the simulation starts, and the arm is held from the first step
    delay_controllers = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=gz_spawn_entity,
            on_exit=[spawner('joint_state_broadcaster'),
                     spawner('platform_velocity_controller'),
                     spawner('arm_effort_controller'),
                     arm_control_node,
                     TimerAction(period=5.0, actions=[unpause_simulation])],
        )
    )


    return LaunchDescription(declared_arguments + [
        gz_resource_path,
        robot_state_publisher_node,
        gazebo_ignition,
        gz_spawn_entity,
        clock_bridge,
        sensors_bridge,
        delay_controllers,
    ])
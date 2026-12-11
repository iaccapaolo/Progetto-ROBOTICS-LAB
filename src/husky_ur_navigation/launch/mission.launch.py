"""Whole mission in one launch (phase 5): simulation, arm control, vision, navigation, alignment, coordinator.

Structure of husky_navigation.launch.py (from fra2mo_navigation.launch.py of the course package ros2_fra2mo):
the existing launch files are included, the alignment node and the coordinator are started as nodes.
Navigation starts nav_delay seconds after the simulation, when the robot is in Gazebo and the simulation runs.
With use_slam true the navigation builds the map while moving (phase 6); without a saved map the coordinator
recognizes the blocked passage from the wall seen by the camera (obstacle_check camera).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    nav_dir = FindPackageShare('husky_ur_navigation')

    world = LaunchConfiguration('world')
    rviz = LaunchConfiguration('rviz')
    mission = LaunchConfiguration('mission')
    nav_delay = LaunchConfiguration('nav_delay')
    use_slam = LaunchConfiguration('use_slam')
    remove_wall = LaunchConfiguration('remove_wall')

    declared_arguments = [
        DeclareLaunchArgument('world', default_value='arena', description='World: arena, office, office_test, warehouse or wall'),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz'),
        DeclareLaunchArgument('mission', default_value='true',
                              description='Start the mission coordinator; false: all the nodes, steps by hand'),
        DeclareLaunchArgument('nav_delay', default_value='15.0',
                              description='Seconds between the simulation and the navigation'),
        DeclareLaunchArgument('use_slam', default_value='false',
                              description='Navigation without a prior map (SLAM and Nav2); false: saved map and AMCL. '
                                          'Not named slam: nav2_bringup declares an argument slam'),
        DeclareLaunchArgument('remove_wall', default_value='false',
                              description='With use_slam: remove the movable wall (test of the navigation alone)'),
        DeclareLaunchArgument('goal_x', default_value='6.0', description='Final goal x in the map frame (m)'),
        DeclareLaunchArgument('goal_y', default_value='0.0', description='Final goal y in the map frame (m)'),
        DeclareLaunchArgument('goal_yaw', default_value='0.0', description='Final goal yaw in the map frame (rad)'),
        DeclareLaunchArgument('wall_detection', default_value='aruco',
                              description='Source of the wall pose for the grasp: aruco or depth (markerless)'),
    ]

    # Simulation, arm control, ArUco detection, grasp node. In a scoped group: the arguments declared by
    # husky_ur_kdl.launch.py (params_file = kdl_param.yaml, ...) stay inside and do not reach the navigation
    # launch, which declares an argument with the same name
    simulation = GroupAction(
        scoped=True,
        actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([FindPackageShare('husky_ur_control'), 'launch', 'husky_ur_kdl.launch.py'])),
            launch_arguments={'world': world, 'wall_detection': LaunchConfiguration('wall_detection')}.items(),
        )],
    )

    # Navigation: saved map and AMCL, or SLAM (use_slam); command relay, RViz
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([nav_dir, 'launch', 'husky_navigation.launch.py'])),
        launch_arguments={
            'use_slam': use_slam,
            'world': world,
            'remove_wall': remove_wall,
            'rviz': rviz,
            'params_file': PathJoinSubstitution([nav_dir, 'config', 'navigation.yaml']),
        }.items(),
    )

    laser_align = Node(
        package='husky_ur_navigation',
        executable='laser_align_node',
        parameters=[{'use_sim_time': True}],
        # Relative topics of the node: commands to the alignment input of twist_mux, front lidar
        remappings=[('cmd_vel', '/platform/cmd_vel_align'),
                    ('scan', '/platform/scan')],
        output='screen',
    )

    coordinator = Node(
        package='husky_ur_navigation',
        executable='mission_coordinator.py',
        parameters=[PathJoinSubstitution([nav_dir, 'config', 'mission.yaml']),
                    {'use_sim_time': True,
                     'goal_x': LaunchConfiguration('goal_x'),
                     'goal_y': LaunchConfiguration('goal_y'),
                     'goal_yaw': LaunchConfiguration('goal_yaw'),
                     # Saved map: obstacle outside the map; SLAM (no static map): wall seen by the camera
                     'obstacle_check': PythonExpression(["'camera' if '", use_slam, "' == 'true' else 'map'"])}],
        condition=IfCondition(mission),
        output='screen',
    )

    # Navigation and mission nodes once the robot is in the running simulation
    delayed = TimerAction(period=nav_delay, actions=[navigation, laser_align, coordinator])

    return LaunchDescription(declared_arguments + [simulation, delayed])
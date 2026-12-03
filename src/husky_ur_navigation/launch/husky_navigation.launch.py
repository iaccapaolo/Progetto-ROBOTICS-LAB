"""Localization and navigation of the base (from fra2mo_navigation.launch.py and fra2mo_explore.launch.py of the course
package ros2_fra2mo).

use_slam false (default): navigation on the saved map. nav2_bringup bringup_launch.py starts map_server and AMCL
(map -> odom) and the Nav2 servers.
use_slam true: navigation without a prior map. husky_slam.launch.py builds the map while the base moves and publishes
map -> odom, in place of map_server and AMCL, and nav2_bringup navigation_launch.py starts only the Nav2 servers,
which plan on the map that grows, also through unknown space (allow_unknown of the planner).
In both cases: relay of the Nav2 commands to the base controller and RViz.
Run it while the simulation is running (husky_ur_kdl.launch.py), then send goals with "Nav2 Goal" in RViz.
The argument is called use_slam, not slam: bringup_launch.py declares an argument slam, evaluated as a Python boolean,
and launch configurations reach the included launch files.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    nav_dir = FindPackageShare('husky_ur_navigation')
    nav2_launch_dir = PathJoinSubstitution([FindPackageShare('nav2_bringup'), 'launch'])

    use_slam = LaunchConfiguration('use_slam')
    map_yaml_file = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    world = LaunchConfiguration('world')
    remove_wall = LaunchConfiguration('remove_wall')
    rviz = LaunchConfiguration('rviz')

    declared_arguments = [
        DeclareLaunchArgument('use_slam', default_value='false',
                              description='true: map built while navigating (SLAM); false: saved map and AMCL'),
        DeclareLaunchArgument('map', default_value=PathJoinSubstitution([nav_dir, 'maps', 'arena.yaml']),
                              description='Saved map (only with use_slam false)'),
        DeclareLaunchArgument('params_file', default_value=PathJoinSubstitution([nav_dir, 'config', 'navigation.yaml']),
                              description='Parameters of AMCL and Nav2'),
        DeclareLaunchArgument('use_sim_time', default_value='true', description='Use simulation (Gazebo) clock'),
        DeclareLaunchArgument('world', default_value='arena',
                              description='Gazebo world, for the removal of the wall (only with use_slam true)'),
        DeclareLaunchArgument('remove_wall', default_value='false',
                              description='Remove the movable wall (only with use_slam true: test of the navigation alone)'),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz with the navigation view'),
    ]

    # Saved map: map_server, AMCL and the Nav2 servers
    saved_map_navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([nav2_launch_dir, 'bringup_launch.py'])),
        launch_arguments={'map': map_yaml_file, 'params_file': params_file, 'use_sim_time': use_sim_time}.items(),
        condition=UnlessCondition(use_slam),
    )

    # No prior map: our SLAM (husky_slam.launch.py, slam.yaml of phase 4) and the Nav2 servers without map_server and
    # AMCL. SLAM in a scoped group: husky_slam.launch.py declares an argument rviz too, and the value given here must
    # not reach the RViz of this launch
    slam = GroupAction(
        scoped=True,
        condition=IfCondition(use_slam),
        actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([nav_dir, 'launch', 'husky_slam.launch.py'])),
            launch_arguments={'use_sim_time': use_sim_time, 'world': world, 'remove_wall': remove_wall,
                              'rviz': 'false'}.items(),
        )],
    )
    slam_navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([nav2_launch_dir, 'navigation_launch.py'])),
        launch_arguments={'params_file': params_file, 'use_sim_time': use_sim_time}.items(),
        condition=IfCondition(use_slam),
    )

    # Nav2 velocity commands (/cmd_vel) to the Husky base controller
    cmd_vel_relay = Node(
        package='husky_ur_navigation',
        executable='cmd_vel_relay.py',
        output='screen',
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', PathJoinSubstitution([nav_dir, 'rviz', 'navigation.rviz'])],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(rviz),
        output='screen',
    )

    return LaunchDescription(declared_arguments + [
        saved_map_navigation,
        slam,
        slam_navigation,
        cmd_vel_relay,
        rviz_node,
    ])
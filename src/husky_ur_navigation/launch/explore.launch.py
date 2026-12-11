"""Saved map of the arena in one launch: simulation, SLAM, automatic exploration, map saved, shutdown.

1. simulation of the arena (husky_ur_kdl.launch.py: the arm holds its home pose, the base at rest at the spawn point);
2. after slam_delay seconds, when the robot is in the running simulation: husky_slam.launch.py, which removes the
   movable walls (they must not be part of the static map) and starts slam_toolbox, and explore_arena.py, which
   drives the base along the arena;
3. when the exploration ends with success, map_saver_cli saves the map, then the launch shuts down. If the exploration
   fails, nothing is saved.
The map is written by default over maps/arena.pgm and arena.yaml in the source folder of the package (not in the
install folder, where it would be lost at the next build): rebuild husky_ur_navigation to install it.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, GroupAction, IncludeLaunchDescription,
                            LogInfo, RegisterEventHandler, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def source_map_path():
    """<workspace>/src/husky_ur_navigation/maps/arena, from the install folder <workspace>/install/<pkg>/share/<pkg>."""
    share = get_package_share_directory('husky_ur_navigation')
    workspace = os.path.abspath(os.path.join(share, '..', '..', '..', '..'))
    maps = os.path.join(workspace, 'src', 'husky_ur_navigation', 'maps')
    return os.path.join(maps if os.path.isdir(maps) else os.getcwd(), 'arena')


def generate_launch_description():
    nav_dir = FindPackageShare('husky_ur_navigation')

    declared_arguments = [
        DeclareLaunchArgument('map', default_value=source_map_path(),
                              description='Saved map, path without extension (.pgm and .yaml are added)'),
        DeclareLaunchArgument('slam_delay', default_value='15.0',
                              description='Seconds between the simulation and SLAM with the exploration'),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz with the SLAM view'),
    ]

    # Simulation of the arena with the arm control. Scoped: its arguments do not reach the SLAM launch
    simulation = GroupAction(
        scoped=True,
        actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([FindPackageShare('husky_ur_control'), 'launch', 'husky_ur_kdl.launch.py'])),
            launch_arguments={'world': 'arena'}.items(),
        )],
    )

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([nav_dir, 'launch', 'husky_slam.launch.py'])),
        launch_arguments={'world': 'arena', 'remove_wall': 'true', 'rviz': LaunchConfiguration('rviz')}.items(),
    )

    explorer = Node(
        package='husky_ur_navigation',
        executable='explore_arena.py',
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    save_map = ExecuteProcess(
        cmd=['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', LaunchConfiguration('map'),
             '--ros-args', '-p', 'save_map_timeout:=10.0', '-p', 'use_sim_time:=true'],
        output='screen',
    )

    def after_exploration(event, context):
        if event.returncode == 0:
            return [LogInfo(msg='Exploration completed: saving the map'), save_map]
        return [LogInfo(msg='Exploration failed: map not saved'), EmitEvent(event=Shutdown(reason='exploration failed'))]

    return LaunchDescription(declared_arguments + [
        simulation,
        TimerAction(period=LaunchConfiguration('slam_delay'), actions=[slam, explorer]),
        RegisterEventHandler(OnProcessExit(target_action=explorer, on_exit=after_exploration)),
        RegisterEventHandler(OnProcessExit(
            target_action=save_map,
            on_exit=[LogInfo(msg=['Map saved in ', LaunchConfiguration('map'), '.pgm/.yaml']),
                     EmitEvent(event=Shutdown(reason='map saved'))])),
    ])

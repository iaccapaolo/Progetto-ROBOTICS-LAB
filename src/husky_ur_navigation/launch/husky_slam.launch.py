"""SLAM of the arena with slam_toolbox (from fra2mo_slam.launch.py of the course package ros2_fra2mo).

Run it while the simulation is running (husky_ur_kdl.launch.py), then drive the base with
teleop_twist_keyboard and save the map with nav2_map_server map_saver_cli.
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory
from launch.conditions import IfCondition

def generate_launch_description():
    slam_params_file = LaunchConfiguration('slam_params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    rviz_config_file = os.path.join(get_package_share_directory('husky_ur_navigation'), 'rviz', 'slam_view.rviz')

    slam_params_file_arg = DeclareLaunchArgument(
        'slam_params_file',
        default_value=PathJoinSubstitution(
            [FindPackageShare('husky_ur_navigation'), 'config', 'slam.yaml']
        ),
        description='Full path to the ROS2 parameters file to use for the slam_toolbox node',
    )

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time', default_value='true', description='Use simulation/Gazebo clock'
    )

    world_arg = DeclareLaunchArgument(
        'world', default_value='arena', description='Name of the Gazebo world being mapped'
    )

    remove_wall_arg = DeclareLaunchArgument(
        'remove_wall', default_value='true',
        description='Remove the movable walls from the simulation (true to build the static map)'
    )

    rviz_arg = DeclareLaunchArgument(
        'rviz', default_value='true', description='Start RViz with the SLAM view'
    )

    # The movable walls must not be part of the static map: remove all of them (wall_1, wall_2, ...) from the simulation
    remove_wall = ExecuteProcess(
        cmd=['bash', '-c', [
            'for wall in $(ign model --list | grep -o "wall_[0-9]*"); do ign service -s /world/',
            LaunchConfiguration('world'), '/remove --reqtype ignition.msgs.Entity --reptype ignition.msgs.Boolean',
            ' --timeout 3000 --req "name: \\"$wall\\" type: MODEL"; done']],
        output='screen',
        condition=IfCondition(LaunchConfiguration('remove_wall')),
    )

    slam_node = Node(
        package='slam_toolbox',
        executable='sync_slam_toolbox_node',  
        name='slam',
        parameters=[slam_params_file, {'use_sim_time': use_sim_time}],
    )

    # RViz node
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_file],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(LaunchConfiguration('rviz')),
        output='screen'
    )

    return LaunchDescription([use_sim_time_arg, slam_params_file_arg, world_arg, remove_wall_arg, rviz_arg,
                              remove_wall, slam_node, rviz_node])
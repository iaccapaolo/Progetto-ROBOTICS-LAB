"""Launch the Husky + UR5e simulation and the KDL trajectory node."""

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Robot in Gazebo, with its controllers (in place of iiwa.launch.py)
    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('husky_ur_description'),
                'launch',
                'gazebo.launch.py',
            )
        ),
    )

    params_file_arg = DeclareLaunchArgument(
        "params_file",
        default_value=PathJoinSubstitution([
            FindPackageShare("husky_ur_control"),
            "config",
            "kdl_param.yaml",
        ]),
        description="YAML with node parameters"
    )

    kdl_node = Node(
        package='husky_ur_control',
        executable='ros2_kdl_node',
        output='screen',
        parameters=[
            LaunchConfiguration("params_file"),
            {'cmd_interface': LaunchConfiguration('cmd_interface'),
             'traj_type': LaunchConfiguration('traj_type'),
             's_type': LaunchConfiguration('s_type'),
             'use_sim_time': True,
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'cmd_interface',
            default_value='effort',
            choices=['effort'],
            description='Command interface of the KDL node: the arm only declares the effort interface.',
        ),
        DeclareLaunchArgument(
            'traj_type',
            default_value='linear',
            choices=['linear', 'circular'],
            description='Geometric trajectory type.',
        ),
        DeclareLaunchArgument(
            's_type',
            default_value='trapezoidal',
            choices=['trapezoidal', 'cubic'],
            description='Trajectory time-scaling profile.',
        ),
        bringup,
        params_file_arg,
        kdl_node,
    ])
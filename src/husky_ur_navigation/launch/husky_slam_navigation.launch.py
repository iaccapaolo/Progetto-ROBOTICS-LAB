"""Navigation without a prior map: SLAM and Nav2 together (from fra2mo_explore.launch.py of the course package ros2_fra2mo).

slam_toolbox builds the map while the base moves and publishes map -> odom, in place of map_server and AMCL;
Nav2 plans on the map that grows, also through unknown space (allow_unknown of the planner).
Run it while the simulation is running (husky_ur_kdl.launch.py).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    nav_dir = FindPackageShare('husky_ur_navigation')
    use_sim_time = LaunchConfiguration('use_sim_time')
    remove_wall = LaunchConfiguration('remove_wall')
    rviz = LaunchConfiguration('rviz')

    declared_arguments = [
        DeclareLaunchArgument('use_sim_time', default_value='true', description='Use simulation (Gazebo) clock'),
        DeclareLaunchArgument('remove_wall', default_value='false',
                              description='Remove the movable wall (test of the navigation alone)'),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz with the navigation view'),
    ]

    # SLAM: /map and map -> odom, without its own RViz. In a scoped group: the SLAM launch declares an argument
    # rviz too, and the value given here must not reach the RViz of this launch
    slam = GroupAction(
        scoped=True,
        actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([nav_dir, 'launch', 'husky_slam.launch.py'])),
            launch_arguments={'use_sim_time': use_sim_time, 'remove_wall': remove_wall, 'rviz': 'false'}.items(),
        )],
    )

    # Nav2 servers without map_server and AMCL (navigation_launch.py instead of bringup_launch.py, as in the course)
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('nav2_bringup'), 'launch', 'navigation_launch.py'])),
        launch_arguments={'use_sim_time': use_sim_time,
                          'params_file': PathJoinSubstitution([nav_dir, 'config', 'navigation.yaml'])}.items(),
    )

    # Nav2 velocity commands (/cmd_vel) to the Husky base controller
    cmd_vel_relay = Node(package='husky_ur_navigation', executable='cmd_vel_relay.py', output='screen')

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', PathJoinSubstitution([nav_dir, 'rviz', 'navigation.rviz'])],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(rviz),
        output='screen',
    )

    return LaunchDescription(declared_arguments + [slam, nav2, cmd_vel_relay, rviz_node])
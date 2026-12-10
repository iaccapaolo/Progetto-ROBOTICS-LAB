"""Launch the Husky + UR5e simulation and the KDL trajectory node."""

import os
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression


def payload_from_sdf(world_file, model_name):
    """Mass, centre of mass and inertia of a model of the world, as payload of the gripper.

    The centre of mass is expressed in the grasp point frame: the grasp point touches the top
    of the grasp plate and its z axis points down, into the object. The plate is assumed centred
    above the centre of mass, with the gripper aligned to the object axes (diagonal inertia).
    """
    model = ET.parse(world_file).getroot().find(f".//model[@name='{model_name}']")
    link = model.find('link')
    inertial = link.find('inertial')
    mass = float(inertial.find('mass').text)
    inertia = [float(inertial.find('inertia/' + k).text) for k in ('ixx', 'iyy', 'izz')]
    com_pose = inertial.find('pose')
    com_z = float(com_pose.text.split()[2]) if com_pose is not None else 0.0
    plate = link.find("visual[@name='grasp_plate']")
    plate_z = float(plate.find('pose').text.split()[2])
    plate_thickness = float(plate.find('geometry/box/size').text.split()[2])
    plate_top = plate_z + plate_thickness / 2
    return {'payload_mass': mass,
            'payload_com': [0.0, 0.0, plate_top - com_z],
            'payload_inertia': inertia}



def generate_launch_description():
    # The wall held by the gripper: its dynamic data are read from its model file
    wall_model = os.path.join(get_package_share_directory('husky_ur_description'), 'models', 'wall', 'model.sdf')
    payload = payload_from_sdf(wall_model, 'wall')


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
        },
        payload,
        ],
    )

    # ArUco detector on the wrist camera (parameters of aruco_ros single.launch.py,
    # with our camera frame and topics): pose of marker 201 expressed in arm_base_link
    aruco_single_params = {
        'image_is_rectified': True,      # simulated camera, no distortion
        'marker_size': 0.08,             # side of the black square (m)
        'marker_id': 201,
        'reference_frame': 'arm_base_link',
        'camera_frame': 'arm_camera_optical_frame',
        'marker_frame': 'aruco_marker_frame',
        'corner_refinement': 'LINES',
        'use_sim_time': True,
    }

    aruco_single = Node(
        package='aruco_ros',
        executable='single',
        name='aruco_single',
        parameters=[aruco_single_params],
        remappings=[('/camera_info', '/arm/camera/camera_info'),
                    ('/image', '/arm/camera/image')],
        output='screen',
    )

    # Markerless wall detection from the depth image of the wrist camera (PCL)
    wall_detector = Node(
        package='husky_ur_control',
        executable='wall_detector_node',
        parameters=[{'use_sim_time': True}],
        remappings=[('depth_image', '/arm/camera/depth_image'),
                    ('color_image', '/arm/camera/image'),
                    ('camera_info', '/arm/camera/camera_info')],
        output='screen',
    )
    
    # Grasp steps from the wall pose: the ArUco marker (wall_detection aruco) or the depth image (depth)
    aruco_grasp = Node(
        package='husky_ur_control',
        executable='aruco_grasp_node',
        output='screen',
        parameters=[LaunchConfiguration("params_file"), {'use_sim_time': True}],
        remappings=[('wall_pose', PythonExpression([
            "'/aruco_single/pose' if '", LaunchConfiguration('wall_detection'),
            "' == 'aruco' else '/wall_detector/pose'"]))],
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
        DeclareLaunchArgument(
            'wall_detection',
            default_value='aruco',
            choices=['aruco', 'depth'],
            description='Source of the wall pose for the grasp: ArUco marker or depth image (markerless).',
        ),
        bringup,
        params_file_arg,
        kdl_node,
        aruco_single,      
        wall_detector,
        aruco_grasp,
    ])
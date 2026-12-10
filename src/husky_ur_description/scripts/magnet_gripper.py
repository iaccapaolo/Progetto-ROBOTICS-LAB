#! /usr/bin/env python3
"""Magnetic gripper with several walls: the attach request goes to the wall under the gripper (phase 6.4).

Structure of the publisher/subscriber nodes of the course package ros2_package.
A Gazebo DetachableJoint fixes one given model, at any distance: the robot has one joint for each wall (wall_1,
wall_2, ...), and this node chooses which one, as the physics of a magnet would do. The wall whose centre is within
max_distance of the grasp point, seen from above, is attached (the height of the gripper on the plate is checked by
aruco_grasp_node before the request). The true poses of Gazebo are used only here, to simulate the gripper, not to find
the walls. The other nodes see one gripper: /arm/gripper/attach, detach and state.
"""

import math

from geometry_msgs.msg import Pose
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Empty, String
from tf2_ros import Buffer, TransformException, TransformListener


class MagnetGripper(Node):

    def __init__(self):
        super().__init__('magnet_gripper')
        self.declare_parameter('walls', ['wall_1'])
        self.declare_parameter('max_distance', 0.03)     # m, farther walls are not attached
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('gripper_frame', 'arm_grasp_point')

        self.base = None         # true pose of the base in the world (2D)
        self.poses = {}          # true pose of each wall in the world
        self.held = None         # wall attached, or asked to attach
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.state_publisher = self.create_publisher(String, '/arm/gripper/state', 10)
        self.attach_publishers = {}
        self.detach_publishers = {}
        for wall in self.get_parameter('walls').value:
            self.attach_publishers[wall] = self.create_publisher(Empty, f'/arm/gripper/{wall}/attach', 10)
            self.detach_publishers[wall] = self.create_publisher(Empty, f'/arm/gripper/{wall}/detach', 10)
            self.create_subscription(String, f'/arm/gripper/{wall}/state',
                                     lambda msg, wall=wall: self.state_callback(wall, msg), 10)
            self.create_subscription(Pose, f'/model/{wall}/pose',
                                     lambda msg, wall=wall: self.poses.update({wall: msg}), 10)
        self.create_subscription(Odometry, '/platform/ground_truth', self.base_callback, 10)
        self.create_subscription(Empty, '/arm/gripper/attach', self.attach_callback, 10)
        self.create_subscription(Empty, '/arm/gripper/detach', self.detach_callback, 10)

    def base_callback(self, msg):
        self.base = msg.pose.pose

    def attach_callback(self, _):
        if self.base is None or not self.poses:
            self.get_logger().warn('Attach refused: no pose from Gazebo yet')
            return
        try:
            t = self.tf_buffer.lookup_transform(
                self.get_parameter('base_frame').value, self.get_parameter('gripper_frame').value, Time()).transform
        except TransformException as e:
            self.get_logger().warn(f'Attach refused: {e}')
            return
        # Grasp point in the world frame, seen from above
        q = self.base.orientation
        yaw = 2.0 * math.atan2(q.z, q.w)
        x = self.base.position.x + math.cos(yaw) * t.translation.x - math.sin(yaw) * t.translation.y
        y = self.base.position.y + math.sin(yaw) * t.translation.x + math.cos(yaw) * t.translation.y
        distance, wall = min((math.hypot(p.position.x - x, p.position.y - y), name) for name, p in self.poses.items())
        if distance > self.get_parameter('max_distance').value:
            self.get_logger().warn(f'Attach refused: the closest wall, {wall}, is {distance:.3f} m away')
            return
        self.get_logger().info(f'Attaching {wall}, centre {1000 * distance:.1f} mm from the grasp point')
        self.held = wall
        self.attach_publishers[wall].publish(Empty())

    def detach_callback(self, _):
        if self.held is not None:
            self.detach_publishers[self.held].publish(Empty())

    def state_callback(self, wall, msg):
        """State of the joint of the held wall: the state of the gripper."""
        if wall != self.held:
            return
        self.state_publisher.publish(msg)
        if msg.data == 'detached':
            self.held = None


def main():
    rclpy.init()
    try:
        rclpy.spin(MagnetGripper())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass                     # end of the simulation
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()

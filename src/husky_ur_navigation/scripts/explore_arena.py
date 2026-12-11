#! /usr/bin/env python3
"""Exploration of the arena for the saved map: the base follows a fixed path while slam_toolbox builds the map.

The path is a list of poses (x, y, yaw) in the map frame, which slam_toolbox places on the base at its first scan
(the base at rest where Gazebo spawned it, so map coincides with the world). For each pose the base drives to (x, y),
turning on the spot first when the point is not ahead, then turns to yaw. The default path crosses the arena through
the passage in the divider, turns back at the east end (the lidar sees only the half plane in front of the base),
returns to the start and turns as at the start: the scans there close the loop and correct the drift.
Rotations are slow: the wheels slip while the base turns on the spot, the main source of odometry error.
The commands go to the navigation input of twist_mux (Nav2 is not running), so the keyboard can always take over.
Exit code 0 when the whole path is done (explore.launch.py then saves the map), 1 if not.
"""

import math
import sys

from geometry_msgs.msg import Twist
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


def angle_diff(a, b):
    """a - b wrapped to [-pi, pi]."""
    return math.atan2(math.sin(a - b), math.cos(a - b))


class ArenaExplorer(Node):

    def __init__(self):
        super().__init__('arena_explorer')
        # Poses (x, y, yaw) in the map frame, flattened: east end of room B facing west, then back to the start
        self.declare_parameter('path', [6.0, 0.0, math.pi, 0.0, 0.0, 0.0])
        self.declare_parameter('linear_speed', 0.3)      # m/s
        self.declare_parameter('angular_speed', 0.25)    # rad/s
        self.declare_parameter('position_tolerance', 0.10)  # m
        self.declare_parameter('yaw_tolerance', 0.03)    # rad
        self.declare_parameter('settle_time', 5.0)       # s, base at rest before moving: the first scans of SLAM
        self.declare_parameter('final_wait', 5.0)        # s, at rest at the end: more than map_update_interval (2 s)
        self.declare_parameter('timeout', 300.0)         # s, whole exploration
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def param(self, name):
        return self.get_parameter(name).value

    def pose(self):
        """(x, y, yaw) of base_footprint in the map frame, or None."""
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_footprint', Time()).transform
        except TransformException:
            return None
        q = t.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return t.translation.x, t.translation.y, yaw

    def send(self, v, w):
        cmd = Twist()
        cmd.linear.x = v
        cmd.angular.z = w
        self.cmd_pub.publish(cmd)

    def wait(self, seconds):
        """Waits seconds of simulation time, base at rest."""
        end = self.get_clock().now() + Duration(seconds=seconds)
        while rclpy.ok() and self.get_clock().now() < end:
            self.send(0.0, 0.0)
            rclpy.spin_once(self, timeout_sec=0.05)

    def step_towards(self, goal):
        """One command towards goal = (x, y, yaw). True when the pose is reached."""
        pose = self.pose()
        if pose is None:
            self.send(0.0, 0.0)
            return False
        x, y, yaw = pose
        v_max, w_max = self.param('linear_speed'), self.param('angular_speed')
        distance = math.hypot(goal[0] - x, goal[1] - y)
        if distance > self.param('position_tolerance'):
            heading = angle_diff(math.atan2(goal[1] - y, goal[0] - x), yaw)
            w = max(-w_max, min(w_max, 1.5 * heading))
            # Point not ahead: turn on the spot first; then forward, slowing down at the end, steering on the way
            v = 0.0 if abs(heading) > 0.3 else min(v_max, 0.8 * distance)
            self.send(v, w)
            return False
        error = angle_diff(goal[2], yaw)
        if abs(error) > self.param('yaw_tolerance'):
            w = max(-w_max, min(w_max, 1.5 * error))
            self.send(0.0, math.copysign(max(abs(w), 0.05), w))
            return False
        self.send(0.0, 0.0)
        return True

    def run(self):
        # SLAM running: map -> odom -> base_footprint available
        self.get_logger().info('Waiting for the map frame of SLAM ...')
        while rclpy.ok() and self.pose() is None:
            rclpy.spin_once(self, timeout_sec=0.1)
        self.wait(self.param('settle_time'))
        flat = self.param('path')
        path = [tuple(flat[i:i + 3]) for i in range(0, len(flat) - len(flat) % 3, 3)]
        deadline = self.get_clock().now() + Duration(seconds=self.param('timeout'))
        for i, goal in enumerate(path):
            self.get_logger().info(f'Pose {i + 1}/{len(path)}: ({goal[0]:.2f}, {goal[1]:.2f}), yaw {goal[2]:.2f} rad')
            while rclpy.ok() and not self.step_towards(goal):
                if self.get_clock().now() > deadline:
                    self.send(0.0, 0.0)
                    self.get_logger().error('Exploration not completed within the timeout: map not saved')
                    return False
                rclpy.spin_once(self, timeout_sec=0.05)
        self.wait(self.param('final_wait'))
        x, y, yaw = self.pose()
        self.get_logger().info(f'Exploration completed at ({x:.2f}, {y:.2f}), yaw {yaw:.3f} rad')
        return True


def main():
    rclpy.init()
    explorer = ArenaExplorer()
    try:
        done = explorer.run()
    except KeyboardInterrupt:
        done = False
    if rclpy.ok():
        explorer.send(0.0, 0.0)
        rclpy.shutdown()
    sys.exit(0 if done else 1)


if __name__ == '__main__':
    main()

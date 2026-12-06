#! /usr/bin/env python3
"""Navigation to a goal with detection of a blocked passage (from reach_goal.py of the course package ros2_fra2mo).

The base goes to the goal with Nav2. Two ways to tell that the passage is blocked (parameter obstacle_check):
- map: with the saved map, any recovery of Nav2 stops the base, then the global costmap must hold an obstacle that is
  not in the static map;
- camera: in an unknown environment (SLAM, no static map), as the laser detection of Basiri et al. (Sect. 3.4): a
  segment of the scan as long as the wall face, confirmed by the wall seen by the wrist camera (wall_detector_node,
  topic /wall_detector/far) a short time ago at the same place. It is checked during the whole navigation, so the
  base stops while it still faces the wall, before Nav2 fails and starts its recoveries. A recovery with the wall
  seen by the camera close to the base also stops it.
When the passage is blocked the node cancels the goal, which stops the base; laser_align_node then brings the base
in front of the wall.
"""

import math

from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_geometry_msgs import do_transform_pose
from tf2_ros import Buffer, TransformException, TransformListener
import time


def yaw_of(q):
    """Yaw of a quaternion (rotation about the vertical)."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class BlockedPassageNavigator(BasicNavigator):

    def __init__(self, node_name='blocked_passage_navigator'):
        super().__init__(node_name)
        # Final goal in the map frame
        self.declare_parameter('goal_x', 6.0)
        self.declare_parameter('goal_y', 0.0)
        self.declare_parameter('goal_yaw', 0.0)
        self.declare_parameter('obstacle_check', 'map')  # map: obstacle not in the static map; camera: wall seen
        self.declare_parameter('map_tolerance', 0.15)    # m, obstacle cells this close to a mapped wall are walls
        self.declare_parameter('min_cells', 3)           # obstacle cells needed to accept an obstacle
        self.declare_parameter('wall_timeout', 10.0)     # s, a wall seen earlier than this no longer counts
        self.declare_parameter('wall_range', 4.0)        # m, largest distance between the base and the wall seen
        # Wall in the scan (Basiri et al., Sect. 3.4): segments as long as the face of the wall
        self.declare_parameter('wall_length', 0.40)      # m, face of the wall
        self.declare_parameter('length_tolerance', 0.05)  # m
        self.declare_parameter('jump_distance', 0.10)    # m, gap between two scan points that ends a segment
        self.declare_parameter('min_points', 5)          # points needed to fit the line of a segment
        self.declare_parameter('match_distance', 0.5)    # m, segment and wall seen by the camera: the same object
        self.declare_parameter('approach_distance', 1.2)  # m, base centre from the wall before the laser alignment
        self.declare_parameter('face_tolerance', 0.5)    # rad, the base turns towards the wall beyond this angle

        self.map = None
        # map_server publishes the map once, transient local: a late subscriber gets it too
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.map_callback, map_qos)

        # Wall seen from afar by the camera: position and yaw in the map frame, time it was seen
        self.wall = None
        # Wall that blocks the passage: position and yaw of its normal in the map frame (from the scan when it was
        # found there, else from the camera)
        self.blockage = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(PoseStamped, '/wall_detector/far', self.wall_callback, 10)
        # Last scan of the front lidar
        self.scan = None
        self.create_subscription(LaserScan, '/platform/scan', self.scan_callback, qos_profile_sensor_data)

    def map_callback(self, msg):
        self.map = msg

    def scan_callback(self, msg):
        self.scan = msg

    def wall_callback(self, msg):
        """Wall seen by the camera: its position and yaw in the map frame, with the pose of the arm at the time of
        the image, so they stay valid while the base moves or turns."""
        try:
            transform = self.tf_buffer.lookup_transform('map', msg.header.frame_id, Time.from_msg(msg.header.stamp))
        except TransformException:
            return    # transform at that time not available yet: the next image will do
        pose = do_transform_pose(msg.pose, transform)
        yaw = yaw_of(pose.orientation)
        x, y = pose.position.x, pose.position.y
        if self.wall is None or math.hypot(x - self.wall[0], y - self.wall[1]) > 0.5:
            self.info(f'Wall seen by the camera at ({x:.2f}, {y:.2f}), yaw {yaw:.2f} rad, in the map frame')
        self.wall = (x, y, yaw, self.get_clock().now())

    def param(self, name):
        return self.get_parameter(name).value

    def make_pose(self, x, y, yaw):
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        return pose

    def wall_near(self, base):
        """True if the camera saw the wall less than wall_timeout seconds ago, within wall_range of the base."""
        if self.wall is None or base is None:
            return False
        x, y, _, seen = self.wall
        age = (self.get_clock().now() - seen).nanoseconds / 1e9
        return age <= self.param('wall_timeout') and math.hypot(x - base[0], y - base[1]) <= self.param('wall_range')

    def walls_in_scan(self):
        """Segments of the last scan as long as the face of the wall (Basiri et al., Sect. 3.4, Fig. 9): list of
        (x, y, yaw of the normal) in the map frame, the normal pointing from the lidar into the wall.

        The scan is split where two consecutive points are farther than jump_distance (as laser_align_node); a line
        is fitted to every segment (total least squares) and its length is the extent of the points along it."""
        msg = self.scan
        if msg is None:
            return []
        try:
            transform = self.tf_buffer.lookup_transform('map', msg.header.frame_id, Time.from_msg(msg.header.stamp))
        except TransformException:
            return []
        lidar_yaw = yaw_of(transform.transform.rotation)
        lidar_x, lidar_y = transform.transform.translation.x, transform.transform.translation.y
        cos_l, sin_l = math.cos(lidar_yaw), math.sin(lidar_yaw)

        ranges = np.asarray(msg.ranges)
        angles = msg.angle_min + np.arange(len(ranges)) * msg.angle_increment
        valid = (ranges > msg.range_min) & (ranges < msg.range_max)
        points = np.column_stack((ranges * np.cos(angles), ranges * np.sin(angles)))   # lidar frame

        jump = self.param('jump_distance')
        min_points = self.param('min_points')
        length = self.param('wall_length')
        tolerance = self.param('length_tolerance')

        # Segments: runs of consecutive valid points without jumps
        segments = []
        current = []
        for i in range(len(ranges)):
            if not valid[i]:
                if current:
                    segments.append(current)
                current = []
                continue
            if current and np.linalg.norm(points[i] - points[current[-1]]) > jump:
                segments.append(current)
                current = []
            current.append(i)
        if current:
            segments.append(current)

        walls = []
        for indices in segments:
            if len(indices) < min_points:
                continue
            p = points[indices]
            c = p.mean(axis=0)
            d = p - c
            phi = 0.5 * math.atan2(2.0 * np.sum(d[:, 0] * d[:, 1]), np.sum(d[:, 0] ** 2) - np.sum(d[:, 1] ** 2))
            s = d @ np.array([math.cos(phi), math.sin(phi)])
            if abs(s.max() - s.min() - length) > tolerance:
                continue
            normal = np.array([-math.sin(phi), math.cos(phi)])
            if normal @ c < 0.0:
                normal = -normal
            # Centre and normal in the map frame (the lidar is level: a rotation about the vertical)
            x = lidar_x + cos_l * c[0] - sin_l * c[1]
            y = lidar_y + sin_l * c[0] + cos_l * c[1]
            walls.append((x, y, math.atan2(normal[1], normal[0]) + lidar_yaw))
        return walls

    def wall_in_scan(self, base):
        """The wall blocking the way, found in the scan and confirmed by the camera: (x, y, yaw of the normal) in the
        map frame, or None. The camera tells the wall from other objects with a face of the same length (its top is
        lower than the walls of the building); the scan gives a more precise position and the normal."""
        if not self.wall_near(base):
            return None
        match = self.param('match_distance')
        for x, y, yaw in self.walls_in_scan():
            if math.hypot(x - self.wall[0], y - self.wall[1]) <= match:
                return (x, y, yaw)
        return None

    def free_in_map(self, x, y):
        """For arrays of points (x, y) in the map frame: True where all the map cells within map_tolerance are
        free. Computed on the whole map at once (NumPy), not cell by cell."""
        info = self.map.info
        k = math.ceil(self.param('map_tolerance') / info.resolution)
        # Cells not free (100 occupied, -1 unknown); outside the map counts as not free
        not_free = np.asarray(self.map.data, dtype=np.int8).reshape(info.height, info.width) != 0
        padded = np.pad(not_free, k, constant_values=True).astype(np.int32)
        # Not-free cells in the (2k+1) x (2k+1) window around every cell, from the integral image
        s = np.pad(padded.cumsum(axis=0).cumsum(axis=1), ((1, 0), (1, 0)))
        w = 2 * k + 1
        window = s[w:, w:] - s[:-w, w:] - s[w:, :-w] + s[:-w, :-w]

        col = np.floor((x - info.origin.position.x) / info.resolution).astype(int)
        row = np.floor((y - info.origin.position.y) / info.resolution).astype(int)
        inside = (row >= 0) & (row < info.height) & (col >= 0) & (col < info.width)
        free = np.zeros(len(x), dtype=bool)
        free[inside] = window[row[inside], col[inside]] == 0
        return free

    def check_obstacle(self):
        """Is the blockage due to an obstacle that can be removed? Its position in the map frame, or None.

        camera: the wall found when the passage was found blocked (scan or camera).
        map: centroid of the lethal cells of the global costmap that are free in the static map.
        """
        if self.param('obstacle_check') == 'camera':
            return (self.blockage[0], self.blockage[1]) if self.blockage is not None else None

        while self.map is None:
            rclpy.spin_once(self, timeout_sec=0.1)
        # The recovery that revealed the blockage cleared the global costmap: retry while the lidar marks it again
        min_cells = self.param('min_cells')
        for _ in range(10):
            costmap = self.getGlobalCostmap()
            m = costmap.metadata
            grid = np.asarray(costmap.data, dtype=np.uint8).reshape(m.size_y, m.size_x)
            j, i = np.nonzero(grid == 254)   # LETHAL_OBSTACLE
            # Centres of the cells in the map frame
            x = m.origin.position.x + (i + 0.5) * m.resolution
            y = m.origin.position.y + (j + 0.5) * m.resolution
            free = self.free_in_map(x, y)
            if np.count_nonzero(free) >= min_cells:
                return float(x[free].mean()), float(y[free].mean())
            time.sleep(0.5)
        return None

    def approach_pose(self, obstacle, base):
        """Pose approach_distance from the wall along its normal, on the side of the base, facing the wall: the base
        then reaches the face of the wall straight, as through a door (the waypoint near the target of Basiri et al.,
        from which the laser alignment starts)."""
        normal = (math.cos(self.blockage[2]), math.sin(self.blockage[2]))
        if normal[0] * (base[0] - obstacle[0]) + normal[1] * (base[1] - obstacle[1]) < 0.0:
            normal = (-normal[0], -normal[1])
        a = self.param('approach_distance')
        return self.make_pose(obstacle[0] + a * normal[0], obstacle[1] + a * normal[1],
                              math.atan2(-normal[1], -normal[0]))

    def face(self, point):
        """Turns the base on the spot towards point (map frame) with the Spin behavior of Nav2: the lidar sees only
        the half plane in front of the base, and a recovery (spin) may have left the wall behind it."""
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_footprint', Time())
        except TransformException as e:
            self.warn(f'Base pose not available: {e}')
            return
        yaw = yaw_of(t.transform.rotation)
        bearing = math.atan2(point[1] - t.transform.translation.y, point[0] - t.transform.translation.x)
        angle = math.atan2(math.sin(bearing - yaw), math.cos(bearing - yaw))
        if abs(angle) < self.param('face_tolerance'):
            return
        self.info(f'Turning towards the wall by {angle:.2f} rad')
        self.spin(spin_dist=angle, time_allowance=15)
        while not self.isTaskComplete():
            self.getFeedback()

    def go_to(self, pose):
        """Goes to pose with Nav2, recoveries included. True if it was reached."""
        self.goToPose(pose)
        while not self.isTaskComplete():
            self.getFeedback()
        return self.getResult() == TaskResult.SUCCEEDED

    def stop_navigation(self):
        """Cancels the goal, which stops the base, and waits for its result: a goal sent before it arrives would be
        canceled too."""
        self.cancelTask()
        while not self.isTaskComplete():
            pass

    def navigate(self, pose):
        """Goes to pose with Nav2. Returns 'reached', 'failed' or 'blocked' (wall in the scan, or a recovery caused
        by the wall: the goal is canceled, which stops the base), and the last position of the base in the map
        frame. When blocked, self.blockage holds the wall."""
        self.goToPose(pose)
        self.blockage = None
        base = None
        recoveries = 0
        while not self.isTaskComplete():
            feedback = self.getFeedback()
            if not feedback:
                continue
            base = (feedback.current_pose.pose.position.x, feedback.current_pose.pose.position.y)
            # Unknown environment: wall found in the scan and confirmed by the camera
            if self.param('obstacle_check') == 'camera':
                wall = self.wall_in_scan(base)
                if wall is not None:
                    self.stop_navigation()
                    self.blockage = wall
                    self.info(f'Wall in the scan at ({wall[0]:.2f}, {wall[1]:.2f}), confirmed by the camera: '
                              f'goal canceled')
                    return 'blocked', base
            # Nav2 started a new recovery: the planner or the controller failed, the path may be blocked
            if feedback.number_of_recoveries > recoveries:
                recoveries = feedback.number_of_recoveries
                if self.param('obstacle_check') == 'map':
                    self.stop_navigation()     # obstacle checked afterwards in the global costmap (check_obstacle)
                    return 'blocked', base
                if self.wall_near(base):
                    self.stop_navigation()
                    self.blockage = self.wall[:3]
                    self.info('Nav2 started a recovery with the wall seen by the camera close: goal canceled')
                    return 'blocked', base
        if self.getResult() == TaskResult.SUCCEEDED:
            return 'reached', base
        return 'failed', base


def run(navigator):
    # Wait for navigation to fully activate (as in reach_goal.py: AMCL already has its initial pose)
    navigator.waitUntilNav2Active(localizer='smoother_server')

    outcome, base = navigator.navigate(navigator.make_pose(
        navigator.param('goal_x'), navigator.param('goal_y'), navigator.param('goal_yaw')))
    if outcome == 'reached':
        navigator.info('Goal reached')
        return
    if outcome == 'failed':
        navigator.error('Goal failed')
        return

    navigator.warn('Path to the goal blocked: goal canceled')
    obstacle = navigator.check_obstacle()
    if obstacle is None:
        navigator.error('No removable obstacle found')
        return
    # The base is stopped where the blockage was found: laser_align_node takes over
    distance = math.hypot(obstacle[0] - base[0], obstacle[1] - base[1])
    navigator.info(f'Obstacle at ({obstacle[0]:.2f}, {obstacle[1]:.2f}) in the map frame, '
                   f'{distance:.2f} m from the base: passage blocked, run the laser alignment')


def main():
    rclpy.init()
    navigator = BlockedPassageNavigator()
    run(navigator)
    rclpy.shutdown()


if __name__ == '__main__':
    main()

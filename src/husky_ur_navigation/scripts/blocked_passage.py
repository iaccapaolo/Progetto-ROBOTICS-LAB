#! /usr/bin/env python3
"""Navigation to a goal with detection of a blocked passage (from reach_goal.py of the course package ros2_fra2mo).

The base goes to the goal with Nav2. Two ways to tell that the passage is blocked (parameter obstacle_check):
- map: with the saved map, any recovery of Nav2 stops the base, then the global costmap must hold an obstacle that is
  not in the static map;
- camera: in an unknown environment (SLAM, no static map), as the laser detection of Basiri et al. (Sect. 3.4): a
  segment of the scan as long as the wall face (laser_align_node, topic /wall_segments), confirmed by a wall seen
  by the wrist camera (wall_detector_node, topic /wall_detector/far) at the same place. It is checked during the whole
  navigation, so the base stops while it still faces the wall, before Nav2 fails and starts its recoveries. A recovery
  with a wall seen by the camera a short time ago close to the base also stops it.
With several walls the node remembers those seen by the camera, in the map frame, and those already set down by the
arm, which are no longer obstacles to remove.
When the passage is blocked the node cancels the goal, which stops the base; laser_align_node then brings the base
in front of the wall.
"""

import math

from geometry_msgs.msg import PoseArray, PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from tf2_geometry_msgs import do_transform_pose
from tf2_ros import Buffer, TransformException, TransformListener
import time


def yaw_of(q):
    """Yaw of a quaternion (rotation about the vertical)."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def quaternion_from_rpy(roll, pitch, yaw):
    """Quaternion (x, y, z, w) of R = Rz(yaw) Ry(pitch) Rx(roll), the convention of setRPY in tf2 and of RPY in KDL."""
    cr, sr = math.cos(roll / 2.0), math.sin(roll / 2.0)
    cp, sp = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
    cy, sy = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
    return (sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)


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
        self.declare_parameter('wall_timeout', 10.0)     # s, recovery of Nav2: only a wall seen after this counts
        self.declare_parameter('wall_range', 8.0)        # m, largest distance between the base and the wall seen
        self.declare_parameter('match_distance', 0.5)    # m, segment of the scan and wall seen by the camera: the same
        self.declare_parameter('approach_distance', 1.5) # m, base centre from the wall before the laser alignment
        self.declare_parameter('approach_min_distance', 1.0)  # m, closest waypoint to the wall, if there is no room farther
        self.declare_parameter('face_tolerance', 0.5)    # rad, the base turns towards the wall beyond this angle
        self.declare_parameter('turn_radius', 0.70)      # m, room needed to turn on the spot (corners of the base: 0.65 m)

        self.map = None
        # The map as a 2D array (rows y, columns x), and the not-free cells counted around every cell (free_in_map),
        # both computed once per map: SLAM publishes a new map every map_update_interval (2 s)
        self.grid = None
        self.window = None
        self.window_k = None
        # map_server publishes the map once, transient local: a late subscriber gets it too
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.map_callback, map_qos)

        # Walls seen from afar by the camera: the last message, the time of its image once in the map frame, and the
        # walls remembered, each as position and yaw in the map frame with the time it was last seen
        self.walls_msg = None
        self.walls_stamp = None
        self.walls = []
        # Walls set down by the arm: positions in the map frame. Images taken before walls_since are not used
        self.placed = []
        self.walls_since = Time(clock_type=self.get_clock().clock_type)
        # Wall that blocks the passage: position and yaw of its normal in the map frame (from the scan when it was
        # found there, else from the camera)
        self.blockage = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(PoseArray, '/wall_detector/far', self.walls_callback, 10)
        # Segments of the last scan as long as the wall face (laser_align_node): the last message, and its segments
        # as position and yaw of the normal in the map frame, with the time of their scan
        self.segments_msg = None
        self.segments = []
        self.segments_stamp = None
        self.create_subscription(PoseArray, '/wall_segments', self.segments_callback, 10)

    def map_callback(self, msg):
        self.map = msg
        self.grid = np.asarray(msg.data, dtype=np.int8).reshape(msg.info.height, msg.info.width)
        self.window = None

    def wait_map(self):
        """Waits for the first map (map_server or SLAM)."""
        while self.map is None:
            rclpy.spin_once(self, timeout_sec=0.1)

    def map_cells(self, cx, cy, radius, condition):
        """Centres (x, y arrays in the map frame) of the map cells within the square of half side radius around
        (cx, cy) where condition (on the cell values) holds. Only that part of the map is read, not the whole map."""
        info = self.map.info
        res, ox, oy = info.resolution, info.origin.position.x, info.origin.position.y
        c0 = max(int(math.floor((cx - radius - ox) / res)), 0)
        c1 = min(int(math.ceil((cx + radius - ox) / res)), info.width)
        r0 = max(int(math.floor((cy - radius - oy) / res)), 0)
        r1 = min(int(math.ceil((cy + radius - oy) / res)), info.height)
        if c0 >= c1 or r0 >= r1:
            return np.empty(0), np.empty(0)
        rows, cols = np.nonzero(condition(self.grid[r0:r1, c0:c1]))
        return ox + (cols + c0 + 0.5) * res, oy + (rows + r0 + 0.5) * res

    def to_map(self, header):
        """Transform from the frame of a stamped message to the map frame, at the time of the message: the pose of
        that frame at that time comes from the odometry (odom as fixed frame), the correction of SLAM (map -> odom)
        is the latest one. slam_toolbox publishes it with a delay, and a lookup of map at the time of the message
        would need an extrapolation into the future. Raises TransformException if not available."""
        return self.tf_buffer.lookup_transform_full(
            'map', Time(), header.frame_id, Time.from_msg(header.stamp), 'odom')

    def walls_callback(self, msg):
        self.walls_msg = msg

    def pending_to_map(self, msg, done_stamp, what):
        """Transform to the map frame (to_map) of the last message of a topic, if it is new (stamp not done_stamp);
        None if there is nothing new or the transform is not available yet. Called in the loop of navigate, not in
        the callbacks: the odometry of the time of the message may arrive a few milliseconds after it, and the TF
        listener of this node receives it only between two callbacks, so the message is tried again at the next
        loop. A warning only if a message stays without transform for more than 0.5 s: the detection would never
        happen."""
        if msg is None or msg.header.stamp == done_stamp:
            return None
        try:
            return self.to_map(msg.header)
        except TransformException as e:
            age = (self.get_clock().now() - Time.from_msg(msg.header.stamp)).nanoseconds / 1e9
            if age > 0.5:
                self.get_logger().warn(f'{what} skipped: {e}', throttle_duration_sec=2.0)
            return None

    def update_walls(self):
        """Walls seen by the camera, in the map frame with the pose of the arm at the time of the image, so they stay
        valid while the base moves or turns. A wall within match_distance of a remembered one is the same wall, seen
        again; one within match_distance of a wall set down by the arm is that wall, and is ignored."""
        transform = self.pending_to_map(self.walls_msg, self.walls_stamp, 'Walls seen by the camera')
        if transform is None:
            return
        self.walls_stamp = self.walls_msg.header.stamp
        if Time.from_msg(self.walls_stamp) < self.walls_since:
            return
        for pose in self.walls_msg.poses:
            p = do_transform_pose(pose, transform)
            x, y, yaw = p.position.x, p.position.y, yaw_of(p.orientation)
            if self.close_to(self.placed, x, y):
                continue
            known = self.close_to(self.walls, x, y)
            if not known:
                self.info(f'Wall seen by the camera at ({x:.2f}, {y:.2f}), yaw {yaw:.2f} rad, in the map frame')
            self.walls = [w for w in self.walls if w not in known] + [(x, y, yaw, self.get_clock().now())]

    def close_to(self, places, x, y):
        """The places (tuples that start with x, y) within match_distance of the point, the closest first."""
        near = [(math.hypot(p[0] - x, p[1] - y), p) for p in places]
        near = [n for n in near if n[0] <= self.param('match_distance')]
        return [p for _, p in sorted(near, key=lambda n: n[0])]

    def wall_placed(self, x, y):
        """A wall was removed and set down at (x, y), map frame: no longer an obstacle to remove. The walls seen are
        forgotten: the removed one is not there any more, and while the arm works the camera sees the passage from
        close up, where parts of the building can look like a wall. The others are seen again from the travel pose."""
        self.placed.append((x, y))
        self.walls = []
        self.blockage = None
        self.walls_since = self.get_clock().now()

    def param(self, name):
        return self.get_parameter(name).value

    def make_pose(self, x, y, yaw):
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = x
        pose.pose.position.y = y
        q = pose.pose.orientation
        q.x, q.y, q.z, q.w = quaternion_from_rpy(0.0, 0.0, yaw)
        return pose

    def segments_callback(self, msg):
        self.segments_msg = msg

    def update_segments(self):
        """Segments of the last scan as long as the wall face, from the base frame at the time of the scan to the map
        frame, once per scan."""
        msg = self.segments_msg
        transform = self.pending_to_map(msg, self.segments_stamp, 'Wall segments of the scan')
        if transform is None:
            return
        self.segments = []
        for pose in msg.poses:
            p = do_transform_pose(pose, transform)
            self.segments.append((p.position.x, p.position.y, yaw_of(p.orientation)))
        self.segments_stamp = msg.header.stamp

    def walls_near(self, base):
        """The walls seen by the camera within wall_range of the base, the closest first."""
        self.update_walls()
        if base is None:
            return []
        near = [(math.hypot(w[0] - base[0], w[1] - base[1]), w) for w in self.walls]
        near = [n for n in near if n[0] <= self.param('wall_range')]
        return [w for _, w in sorted(near, key=lambda n: n[0])]

    def wall_in_scan(self, base):
        """The closest wall found in the scan and confirmed by the camera: (x, y, yaw of the normal) in the map frame,
        or None. The camera tells the wall from other objects with a face of the same length (its top is lower than
        the walls of the building); the scan gives a more precise position and the normal."""
        walls = self.walls_near(base)
        if walls:
            self.update_segments()
        for wall in walls:
            segments = self.close_to(self.segments, wall[0], wall[1])
            if segments:
                return segments[0]
        return None

    def wall_just_seen(self, base):
        """The closest wall seen by the camera less than wall_timeout seconds ago, or None."""
        now = self.get_clock().now()
        for wall in self.walls_near(base):
            if (now - wall[3]).nanoseconds / 1e9 <= self.param('wall_timeout'):
                return wall[:3]
        return None

    def free_in_map(self, x, y):
        """For arrays of points (x, y) in the map frame: True where all the map cells within map_tolerance are
        free. Computed on the whole map at once (NumPy), not cell by cell, and only once per map."""
        info = self.map.info
        k = math.ceil(self.param('map_tolerance') / info.resolution)
        if self.window is None or self.window_k != k:
            # Cells not free (100 occupied, -1 unknown); outside the map counts as not free
            padded = np.pad(self.grid != 0, k, constant_values=True).astype(np.int32)
            # Not-free cells in the (2k+1) x (2k+1) window around every cell, from the integral image
            s = np.pad(padded.cumsum(axis=0).cumsum(axis=1), ((1, 0), (1, 0)))
            w = 2 * k + 1
            self.window = s[w:, w:] - s[:-w, w:] - s[w:, :-w] + s[:-w, :-w]
            self.window_k = k
        window = self.window

        col = np.floor((x - info.origin.position.x) / info.resolution).astype(int)
        row = np.floor((y - info.origin.position.y) / info.resolution).astype(int)
        inside = (row >= 0) & (row < info.height) & (col >= 0) & (col < info.width)
        free = np.zeros(len(x), dtype=bool)
        free[inside] = window[row[inside], col[inside]] == 0
        return free

    def check_obstacle(self):
        """Is the blockage due to an obstacle that can be removed? Its position in the map frame, or None.

        camera: the wall found when the passage was found blocked (scan or camera).
        map: centroid of the lethal cells of the global costmap that are free in the static map, without those of the
        walls set down by the arm. With more than one new obstacle in view this is a point between them: the worlds
        with several walls need obstacle_check camera.
        """
        if self.param('obstacle_check') == 'camera':
            return (self.blockage[0], self.blockage[1]) if self.blockage is not None else None

        self.wait_map()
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
            for px, py in self.placed:
                free &= np.hypot(x - px, y - py) > self.param('match_distance')
            if np.count_nonzero(free) >= min_cells:
                return float(x[free].mean()), float(y[free].mean())
            time.sleep(0.5)
        return None

    def approach_pose(self, obstacle, base):
        """Pose in front of the wall along its normal, on the side of the base, facing the wall: the base then reaches
        the face of the wall straight, as through a door (the waypoint near the target of Basiri et al., from which
        the laser alignment starts). At approach_distance from the wall if the base can turn on the spot there,
        otherwise closer, down to approach_min_distance: the corners of the base sweep a circle of 0.65 m while it
        turns, so the map must have no obstacle within turn_radius. With no such place, the one with the
        most room. Only the map around the wall is read: an obstacle farther than approach_distance + turn_radius from
        the wall is more than turn_radius from every waypoint, so it cannot change the choice."""
        normal = (math.cos(self.blockage[2]), math.sin(self.blockage[2]))
        if normal[0] * (base[0] - obstacle[0]) + normal[1] * (base[1] - obstacle[1]) < 0.0:
            normal = (-normal[0], -normal[1])
        # Occupied cells of the map (SLAM or saved map), not of the global costmap: the recovery of Nav2 that may have
        # revealed the blockage has just cleared the costmap, and the lidar has not marked it again yet
        self.wait_map()
        a = self.param('approach_distance')
        turn_radius = self.param('turn_radius')
        # Occupied cells (occupied_thresh of map_saver: 0.65) around the wall, centres in the map frame
        x, y = self.map_cells(obstacle[0], obstacle[1], a + turn_radius, lambda g: g >= 65)
        best = None
        while a >= self.param('approach_min_distance') - 1e-6:
            px, py = obstacle[0] + a * normal[0], obstacle[1] + a * normal[1]
            room = float(np.hypot(x - px, y - py).min()) if x.size else math.inf
            if best is None or room > best[2]:
                best = (px, py, room, a)
            if room >= turn_radius:
                break
            a -= 0.05
        px, py, room, a = best
        if room < turn_radius:
            self.warn(f'No room to turn in front of the wall: waypoint with {room:.2f} m to the closest obstacle')
        self.info(f'Waypoint {a:.2f} m in front of the wall, '
                  + (f'{room:.2f} m from the closest obstacle' if math.isfinite(room)
                     else f'no obstacle within {turn_radius:.2f} m'))
        return self.make_pose(px, py, math.atan2(-normal[1], -normal[0]))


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
        self.wait_task()

    def scan_around(self, angle):
        """Turns the base on the spot by angle with the Spin behavior of Nav2: the lidar, which sees only the half
        plane in front of the base, sees all around it. True if the turn was completed."""
        self.info(f'Initial scan: turning on the spot by {angle:.2f} rad')
        self.spin(spin_dist=angle, time_allowance=30)
        return self.wait_task()

    def wait_task(self):
        """Waits for the end of the Nav2 task being executed (goal, spin, cancel), remembering the walls seen in the
        meantime. True if it succeeded."""
        while not self.isTaskComplete():
            self.update_walls()
        return self.getResult() == TaskResult.SUCCEEDED

    def go_to(self, pose):
        """Goes to pose with Nav2, recoveries included. True if it was reached."""
        self.goToPose(pose)
        return self.wait_task()

    def stop_navigation(self):
        """Cancels the goal, which stops the base, and waits for its result: a goal sent before it arrives would be
        canceled too."""
        self.cancelTask()
        self.wait_task()

    def navigate(self, pose):
        """Goes to pose with Nav2. Returns 'reached', 'failed' or 'blocked' (wall in the scan, or a recovery caused
        by the wall: the goal is canceled, which stops the base), and the last position of the base in the map
        frame. When blocked, self.blockage holds the wall."""
        self.goToPose(pose)
        self.blockage = None
        base = None
        recoveries = 0
        camera = self.param('obstacle_check') == 'camera'
        while not self.isTaskComplete():
            feedback = self.getFeedback()
            if not feedback:
                continue
            base = (feedback.current_pose.pose.position.x, feedback.current_pose.pose.position.y)
            # Unknown environment: wall found in the scan and confirmed by the camera
            if camera:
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
                if not camera:
                    self.stop_navigation()     # obstacle checked afterwards in the global costmap (check_obstacle)
                    return 'blocked', base
                wall = self.wall_just_seen(base)
                if wall is not None:
                    self.stop_navigation()
                    # The camera alone may get the yaw of a wall seen in part wrong by 90 degrees (e.g. during the
                    # initial scan): a segment of the scan at the same place gives the position and the normal
                    self.update_segments()
                    segments = self.close_to(self.segments, wall[0], wall[1])
                    self.blockage = segments[0] if segments else wall
                    self.info('Nav2 started a recovery with the wall seen by the camera close: goal canceled'
                              + (' (wall found in the scan)' if segments else ''))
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

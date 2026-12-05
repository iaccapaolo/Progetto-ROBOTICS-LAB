#! /usr/bin/env python3
"""Navigation to a goal with detection of a blocked passage (from reach_goal.py of the course package ros2_fra2mo).

The base goes to the goal with Nav2. If Nav2 starts a recovery, the path may be blocked: the node cancels the goal,
which stops the base, and checks in the global costmap that there is an obstacle not in the static map. The base is
then brought in front of the obstacle by laser_align_node.
"""

import math
import time

from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile


class BlockedPassageNavigator(BasicNavigator):

    def __init__(self, node_name='blocked_passage_navigator'):
        super().__init__(node_name)
        # Final goal in the map frame
        self.declare_parameter('goal_x', 6.0)
        self.declare_parameter('goal_y', 0.0)
        self.declare_parameter('goal_yaw', 0.0)
        self.declare_parameter('map_tolerance', 0.15)  # m, obstacle cells this close to a mapped wall are walls
        self.declare_parameter('min_cells', 3)         # obstacle cells needed to accept an obstacle

        self.map = None
        # map_server publishes the map once, transient local: a late subscriber gets it too
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.map_callback, map_qos)

    def map_callback(self, msg):
        self.map = msg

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

        Here: centroid of the lethal cells of the global costmap that are free in the static map. In an unknown
        environment, without a static map, this method is replaced (e.g. the obstacle classified by the camera);
        the mission does not change.
        """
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

    def navigate(self, pose):
        """Goes to pose with Nav2. Returns 'reached', 'failed' or 'blocked' (at the first recovery the goal is
        canceled, which stops the base), and the last position of the base in the map frame."""
        self.goToPose(pose)
        base = None
        while not self.isTaskComplete():
            feedback = self.getFeedback()
            if feedback:
                base = (feedback.current_pose.pose.position.x, feedback.current_pose.pose.position.y)
                # The planner or the controller failed and Nav2 started a recovery: path blocked
                if feedback.number_of_recoveries > 0:
                    self.cancelTask()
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

    navigator.warn('Path to the goal blocked: Nav2 started a recovery, goal canceled')
    obstacle = navigator.check_obstacle()
    if obstacle is None:
        navigator.error('No obstacle outside the map in the global costmap')
        return
    # The base is stopped where Nav2 found the blockage, heading to the obstacle: laser_align_node takes over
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
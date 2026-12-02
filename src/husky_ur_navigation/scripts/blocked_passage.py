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
        """True if all the map cells within map_tolerance of (x, y) are free."""
        info = self.map.info
        col = int((x - info.origin.position.x) / info.resolution)
        row = int((y - info.origin.position.y) / info.resolution)
        k = math.ceil(self.param('map_tolerance') / info.resolution)
        for r in range(row - k, row + k + 1):
            for c in range(col - k, col + k + 1):
                if not (0 <= r < info.height and 0 <= c < info.width):
                    return False
                if self.map.data[r * info.width + c] != 0:   # 100 occupied, -1 unknown
                    return False
        return True

    def check_obstacle(self):
        """Is the blockage due to an obstacle that can be removed? Its position in the map frame, or None.

        Here: centroid of the lethal cells of the global costmap that are free in the static map. In an unknown
        environment, without a static map, this method is replaced (e.g. the obstacle classified by the camera);
        the mission does not change.
        """
        while self.map is None:
            rclpy.spin_once(self, timeout_sec=0.1)
        # The recovery that revealed the blockage cleared the global costmap: retry while the lidar marks it again
        for _ in range(10):
            costmap = self.getGlobalCostmap()
            m = costmap.metadata
            cells = []
            for j in range(m.size_y):
                for i in range(m.size_x):
                    if costmap.data[j * m.size_x + i] != 254:   # LETHAL_OBSTACLE
                        continue
                    # Centre of the cell in the map frame
                    x = m.origin.position.x + (i + 0.5) * m.resolution
                    y = m.origin.position.y + (j + 0.5) * m.resolution
                    if self.free_in_map(x, y):
                        cells.append((x, y))
            if len(cells) >= self.param('min_cells'):
                return (sum(c[0] for c in cells) / len(cells),
                        sum(c[1] for c in cells) / len(cells))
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
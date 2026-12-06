#! /usr/bin/env python3
"""Mission coordinator: the whole wall-clearing mission, step after step (phase 5, unknown environment in phase 6.3).

Navigation from blocked_passage.py (reach_goal.py of the course package ros2_fra2mo); the other steps are goals of the
project actions, sent as in the client of the ROS 2 tutorial "Writing an action server and client (Python)":
0. arm to the travel pose: wrist camera looking ahead, arm inside the footprint of the base; in an unknown
   environment the base then turns on the spot, so that the lidar sees all around it before the first plan;
1. navigation to the final goal with Nav2, until the passage is found blocked (obstacle outside the saved map, or,
   in an unknown environment, wall found in the scan and confirmed by the camera); in an unknown environment, with
   the wall farther than align_range, Nav2 then brings the base to a waypoint in front of it (Basiri et al.);
2. alignment of the base in front of the wall (AlignBase, laser_align_node);
3. arm to the observation pose (MoveArm, ros2_kdl_node);
4. grasp sequence (GraspStep, aruco_grasp_node), then arm back to the travel pose;
5. navigation to the final goal again.
Every step has a timeout; the mission stops at the first failure and says where.
"""

import math
import time

from action_msgs.msg import GoalStatus
from blocked_passage import BlockedPassageNavigator
from husky_ur_interfaces.action import AlignBase, GraspStep, MoveArm
from nav2_simple_commander.robot_navigator import TaskResult
import rclpy
from rclpy.action import ActionClient

def quaternion_from_rpy(roll, pitch, yaw):
    """Quaternion (x, y, z, w) of R = Rz(yaw) Ry(pitch) Rx(roll), the convention of setRPY in tf2 and of RPY in KDL."""
    cr, sr = math.cos(roll / 2.0), math.sin(roll / 2.0)
    cp, sp = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
    cy, sy = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
    return (sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)

class MissionCoordinator(BlockedPassageNavigator):

    def __init__(self):
        super().__init__('mission_coordinator')
        self.declare_parameter('target_distance', 0.75)             # m, wall face from the base centre
        # Arm poses by name (config/mission.yaml): position of the grasp point in arm_base_link, roll, pitch, yaw
        for name in ('observation', 'travel'):
            self.declare_parameter(f'poses.{name}.position', [0.62, 0.0, 0.40])
            self.declare_parameter(f'poses.{name}.rpy', [0.0, math.pi, 0.0])
        self.declare_parameter('align_timeout', 60.0)               # s
        self.declare_parameter('step_timeout', 30.0)                # s, one arm motion or one grasp step
        self.declare_parameter('retries', 3)                        # attempts of the approach and grasp steps
        self.declare_parameter('align_range', 2.0)                  # m, farther walls: Nav2 to a waypoint first
        self.declare_parameter('initial_scan', 2.0 * math.pi)       # rad turned on the spot at the start (0: none)

        self.align_client = ActionClient(self, AlignBase, '/platform/align_base')
        self.move_client = ActionClient(self, MoveArm, '/arm/move_arm')
        self.grasp_client = ActionClient(self, GraspStep, '/arm/grasp_step')

    def wait_for_servers(self):
        for name, client in (('align_base', self.align_client), ('move_arm', self.move_client),
                             ('grasp_step', self.grasp_client)):
            self.info(f'Waiting for the action server {name}...')
            client.wait_for_server()

    def run_action(self, client, goal, timeout, name):
        """Sends a goal and waits for its result; cancels it after timeout seconds. True if it succeeded."""
        start = self.get_clock().now()
        send_future = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future, timeout_sec=5.0)
        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.error(f'{name}: goal rejected (see the log of the server)')
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=timeout)
        if not result_future.done():
            self.error(f'{name}: no result after {timeout:.0f} s, goal canceled')
            cancel_future = goal_handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self, cancel_future, timeout_sec=5.0)
            return False

        response = result_future.result()
        duration = (self.get_clock().now() - start).nanoseconds / 1e9
        success = response.status == GoalStatus.STATUS_SUCCEEDED and response.result.success
        log = self.info if success else self.warn
        log(f'{name}: {response.result.message} ({duration:.1f} s)')
        return success

    def align(self, wall=None):
        """Base in front of the wall; wall: where it was seen in the map frame (camera), to find it in the scan."""
        goal = AlignBase.Goal()
        goal.target_distance = self.param('target_distance')
        if wall is not None:
            goal.wall_hint.header.frame_id = 'map'
            goal.wall_hint.point.x, goal.wall_hint.point.y = wall
        return self.run_action(self.align_client, goal, self.param('align_timeout'), 'Alignment')

    def move_arm(self, pose_name):
        """Arm to the pose with this name (poses.<name> in config/mission.yaml)."""
        goal = MoveArm.Goal()
        position = goal.pose.position
        orientation = goal.pose.orientation
        position.x, position.y, position.z = self.param(f'poses.{pose_name}.position')
        orientation.x, orientation.y, orientation.z, orientation.w = quaternion_from_rpy(
            *self.param(f'poses.{pose_name}.rpy'))
        return self.run_action(self.move_client, goal, self.param('step_timeout'), f'Arm to {pose_name}')

    def grasp_step(self, command):
        goal = GraspStep.Goal()
        goal.command = command
        return self.run_action(self.grasp_client, goal, self.param('step_timeout'), f'Grasp step {command}')

    def remove_wall(self):
        """Observation pose, grasp sequence, arm back to the observation pose. True if the wall was removed."""
        if not self.move_arm('observation'):
            return False
        # approach and grasp may succeed at a later attempt: marker detected a moment after the motion,
        # wall moved (the grasp step makes a new approach and ends with success false)
        for command in ('approach', 'grasp'):
            for _ in range(self.param('retries')):
                if self.grasp_step(command):
                    break
                time.sleep(1.0)
            else:
                return False
        for command in ('attach', 'lift', 'place', 'lower', 'release'):
            if not self.grasp_step(command):
                return False
        # arm to the travel pose before the base moves again
        return self.move_arm('travel')


def run(coordinator):
    start = coordinator.get_clock().now()

    def elapsed():
        return (coordinator.get_clock().now() - start).nanoseconds / 1e9

    coordinator.waitUntilNav2Active(localizer='smoother_server')
    coordinator.wait_for_servers()
    goal = coordinator.make_pose(
        coordinator.param('goal_x'), coordinator.param('goal_y'), coordinator.param('goal_yaw'))

    # 0. Arm to the travel pose: the camera looks ahead while the base moves
    if not coordinator.move_arm('travel'):
        coordinator.error('Mission failed: arm to the travel pose')
        return

    # Unknown environment: the costmaps hold only what the lidar sees, and the lidar sees only the half plane in
    # front of the base. A turn on the spot at the start shows the whole surroundings (up to 10 m) to the costmaps
    # and to SLAM, so the first plan already knows the walls around the base instead of finding them on the way
    scan_angle = coordinator.param('initial_scan')
    if coordinator.param('obstacle_check') == 'camera' and scan_angle > 0.0:
        coordinator.info(f'Initial scan: turning on the spot by {scan_angle:.2f} rad')
        coordinator.spin(spin_dist=scan_angle, time_allowance=30)
        while not coordinator.isTaskComplete():
            coordinator.getFeedback()
        if coordinator.getResult() == TaskResult.SUCCEEDED:
            coordinator.info(f'Initial scan completed ({elapsed():.1f} s)')
        else:
            coordinator.warn('Initial scan not completed: navigation with what the lidar has seen')

    # 1. Navigation until the passage is found blocked. In an unknown environment Nav2 may give up before the
    #    camera has seen the wall (e.g. the planner fails at a corner while the map is being corrected): new goal
    for attempt in range(coordinator.param('retries')):
        outcome, base = coordinator.navigate(goal)
        if outcome != 'failed':
            break
        coordinator.warn(f'Navigation failed without a wall in sight: attempt {attempt + 2}')
    if outcome == 'reached':
        coordinator.info(f'Goal reached without obstacles in {elapsed():.1f} s')
        return
    if outcome == 'failed':
        coordinator.error('Mission failed: navigation')
        return
    coordinator.warn('Path to the goal blocked: goal canceled')
    obstacle = coordinator.check_obstacle()
    if obstacle is None:
        coordinator.error('Mission failed: no removable obstacle found')
        return
    distance = math.hypot(obstacle[0] - base[0], obstacle[1] - base[1])
    coordinator.info(f'Obstacle at ({obstacle[0]:.2f}, {obstacle[1]:.2f}) in the map frame, '
                     f'{distance:.2f} m from the base ({elapsed():.1f} s)')

    # In an unknown environment the base stops as soon as the scan and the camera see the wall, up to wall_range
    # away. As in Basiri et al. the laser alignment starts within align_range of the wall (2 m in the paper);
    # farther, Nav2 brings the base to a waypoint in front of the wall first. If it cannot (e.g. no room to turn
    # next to a wall) the laser alignment starts from where the base is. The alignment is given the position of the
    # wall, to find it in the scan wherever it is
    hint = None
    if coordinator.param('obstacle_check') == 'camera':
        hint = obstacle
        if distance > coordinator.param('align_range'):
            if coordinator.go_to(coordinator.approach_pose(obstacle, base)):
                coordinator.info(f'Base in front of the wall ({elapsed():.1f} s)')
            else:
                coordinator.warn('Approach with Nav2 failed: laser alignment from here')

    # 2. Base in front of the wall. The lidar sees only the half plane in front of the base: turn towards the wall
    #    first, in case a recovery of Nav2 (spin) has left it behind
    if hint is not None:
        coordinator.face(hint)
    if not coordinator.align(hint):
        coordinator.error('Mission failed: alignment')
        return

    # 3-4. Observation and grasp sequence
    if not coordinator.remove_wall():
        coordinator.error('Mission failed: wall removal')
        return
    coordinator.info(f'Wall removed ({elapsed():.1f} s)')

    # 5. The wall is no longer in the passage: clear it from the costmaps, then go to the goal again. The wall is
    #    forgotten and Nav2 keeps its recoveries: the wall set down next to the base must not stop the navigation.
    #    With SLAM the costmaps hold only what the lidar sees (no static layer, husky_navigation.launch.py), so the
    #    passage is free in them as soon as the lidar sees it, although the base stood still during the removal
    coordinator.clearAllCostmaps()
    coordinator.wall = None
    coordinator.blockage = None
    if not coordinator.go_to(goal):
        coordinator.error('Mission failed: final navigation')
        return
    coordinator.info(f'Mission completed in {elapsed():.1f} s')

def main():
    rclpy.init()
    coordinator = MissionCoordinator()
    run(coordinator)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
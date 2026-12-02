#! /usr/bin/env python3
"""Mission coordinator: the whole wall-clearing mission, step after step (phase 5).

Navigation from blocked_passage.py (reach_goal.py of the course package ros2_fra2mo); the other steps are goals of the
project actions, sent as in the client of the ROS 2 tutorial "Writing an action server and client (Python)":
1. navigation to the final goal with Nav2, until the passage is found blocked;
2. alignment of the base in front of the wall (AlignBase, laser_align_node);
3. arm to the observation pose (MoveArm, ros2_kdl_node);
4. grasp sequence (GraspStep, aruco_grasp_node), then arm back to the observation pose;
5. navigation to the final goal again.
Every step has a timeout; the mission stops at the first failure and says where.
"""

import math
import time

from action_msgs.msg import GoalStatus
from blocked_passage import BlockedPassageNavigator
from husky_ur_interfaces.action import AlignBase, GraspStep, MoveArm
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

    def align(self):
        goal = AlignBase.Goal()
        goal.target_distance = self.param('target_distance')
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

    # 1. Navigation until the passage is found blocked
    outcome, base = coordinator.navigate(goal)
    if outcome == 'reached':
        coordinator.info(f'Goal reached without obstacles in {elapsed():.1f} s')
        return
    if outcome == 'failed':
        coordinator.error('Mission failed: navigation')
        return
    coordinator.warn('Path to the goal blocked: Nav2 started a recovery, goal canceled')
    obstacle = coordinator.check_obstacle()
    if obstacle is None:
        coordinator.error('Mission failed: no obstacle outside the map in the global costmap')
        return
    distance = math.hypot(obstacle[0] - base[0], obstacle[1] - base[1])
    coordinator.info(f'Obstacle at ({obstacle[0]:.2f}, {obstacle[1]:.2f}) in the map frame, '
                     f'{distance:.2f} m from the base ({elapsed():.1f} s)')

    # 2. Base in front of the wall
    if not coordinator.align():
        coordinator.error('Mission failed: alignment')
        return

    # 3-4. Observation and grasp sequence
    if not coordinator.remove_wall():
        coordinator.error('Mission failed: wall removal')
        return
    coordinator.info(f'Wall removed ({elapsed():.1f} s)')

    # 5. The wall is no longer in the passage: clear it from the costmaps, then go to the goal again
    coordinator.clearAllCostmaps()
    outcome, _ = coordinator.navigate(goal)
    if outcome != 'reached':
        coordinator.error(f'Mission failed: final navigation ({outcome})')
        return
    coordinator.info(f'Mission completed in {elapsed():.1f} s')


def main():
    rclpy.init()
    coordinator = MissionCoordinator()
    run(coordinator)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
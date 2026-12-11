#! /usr/bin/env python3
"""Mission coordinator: the whole wall-clearing mission, step after step (phase 5, unknown environment in phase 6.3,
several walls in phase 6.4).

Navigation from blocked_passage.py (reach_goal.py of the course package ros2_fra2mo); the other steps are goals of the
project actions, sent as in the client of the ROS 2 tutorial "Writing an action server and client (Python)":
0. arm to the travel pose: wrist camera looking ahead, arm inside the footprint of the base; in an unknown
   environment the base then turns on the spot, so that the lidar sees all around it before the first plan;
1. navigation to the final goal with Nav2, until the passage is found blocked (obstacle outside the saved map, or,
   in an unknown environment, wall found in the scan and confirmed by the camera); in an unknown environment, with
   the wall farther than align_range, Nav2 then brings the base to a waypoint in front of it (Basiri et al.);
2. alignment of the base in front of the wall (AlignBase, laser_align_node);
3. arm to the observation pose (MoveArm, ros2_kdl_node);
4. side of the deposit, from the map, then grasp sequence (GraspStep, aruco_grasp_node), and arm back to the travel
   pose. After the lift the wall must be gone from the scan (the lidar sees 0.22 m above the floor, the lifted wall
   is higher): if it is still there, the gripper lets it go and the grasp starts again;
5. navigation to the final goal again: steps 1-4 are repeated for every wall found on the way (phase 6.4).
Every step has a timeout; the mission stops at the first failure and says where.
"""

import math
import time

from action_msgs.msg import GoalStatus
from blocked_passage import BlockedPassageNavigator, quaternion_from_rpy, yaw_of
from husky_ur_interfaces.action import AlignBase, GraspStep, MoveArm
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.time import Time
from std_msgs.msg import Empty, String
from tf2_ros import TransformException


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
        self.declare_parameter('retries', 3)                        # attempts of approach, grasp, whole pick-up
        self.declare_parameter('lift_check_distance', 0.10)         # m, wall face still this close after the lift
        self.declare_parameter('align_range', 2.0)                  # m, farther walls: Nav2 to a waypoint first
        self.declare_parameter('initial_scan', 2.0 * math.pi)       # rad turned on the spot at the start (0: none)
        self.declare_parameter('max_walls', 5)                      # walls removed at most, then the mission fails
        # Deposit on the left in arm_base_link, as place_position and place_yaw of aruco_grasp_node; the right one is
        # its mirror image. Size of the wall seen from above: along its x axis, along its y axis (long side)
        self.declare_parameter('deposit_position', [-0.10, 0.65])   # m
        self.declare_parameter('deposit_yaw', math.pi / 2.0)        # rad
        self.declare_parameter('wall_size', [0.10, 0.40])           # m
        self.declare_parameter('deposit_side', 'left')              # side preferred when both have room
        self.declare_parameter('deposit_margin', 0.15)              # m, no obstacle this close to the wall set down
        self.declare_parameter('deposit_room', 1.0)                 # m, more room than this counts the same

        self.align_client = ActionClient(self, AlignBase, '/platform/align_base')
        self.move_client = ActionClient(self, MoveArm, '/arm/move_arm')
        self.grasp_client = ActionClient(self, GraspStep, '/arm/grasp_step')
        # Gripper: release after a failed lift, and its state (magnet_gripper.py)
        self.detach_publisher = self.create_publisher(Empty, '/arm/gripper/detach', 10)
        self.gripper_state = None
        self.create_subscription(String, '/arm/gripper/state', self.gripper_callback, 10)

    def gripper_callback(self, msg):
        self.gripper_state = msg.data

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

    def grasp_step(self, command, side=''):
        goal = GraspStep.Goal()
        goal.command = command
        goal.side = side
        return self.run_action(self.grasp_client, goal, self.param('step_timeout'), f'Grasp step {command}')

    def deposit_side(self):
        """Side of the base where the wall is set down, 'left' or 'right', from the map (SLAM or saved map): there the
        wall set down, as large as the wall with deposit_margin around it, must hold no occupied cell and no wall set
        down before. A side with unknown cells there comes after one without; between two sides with room, the one
        with more room to the closest obstacle (up to deposit_room), then deposit_side. None if neither has room.
        Only the map around each deposit is read: a cell farther than the half diagonal of the wall + deposit_room
        (or deposit_margin) from its centre is farther than that from the wall, so it cannot change the choice."""
        self.wait_map()
        try:
            t = self.tf_buffer.lookup_transform('map', 'arm_base_link', Time()).transform
        except TransformException as e:
            self.warn(f'Pose of the arm base not available: {e}; deposit on the {self.param("deposit_side")}')
            return self.param('deposit_side')
        base_yaw = yaw_of(t.rotation)
        px, py = self.param('deposit_position')
        half_x, half_y = 0.5 * self.param('wall_size')[0], 0.5 * self.param('wall_size')[1]
        margin = self.param('deposit_margin')
        radius = math.hypot(half_x, half_y) + max(self.param('deposit_room'), margin)
        sides = []
        for side, sign in (('left', 1.0), ('right', -1.0)):
            # Wall set down on this side, in the map frame: centre and yaw
            c, s = math.cos(base_yaw), math.sin(base_yaw)
            cx = t.translation.x + c * px - s * sign * py
            cy = t.translation.y + s * px + c * sign * py
            yaw = base_yaw + sign * self.param('deposit_yaw')

            def distance(x, y):
                """Distance of points from the rectangle of the wall set down (0 inside it)."""
                dx = (x - cx) * math.cos(yaw) + (y - cy) * math.sin(yaw)
                dy = -(x - cx) * math.sin(yaw) + (y - cy) * math.cos(yaw)
                return np.hypot(np.maximum(np.abs(dx) - half_x, 0.0), np.maximum(np.abs(dy) - half_y, 0.0))

            # Occupied (occupied_thresh of map_saver: 0.65) and unknown cells around the wall set down
            occupied = self.map_cells(cx, cy, radius, lambda g: g >= 65)
            unknown = self.map_cells(cx, cy, radius, lambda g: g < 0)
            room = float(distance(*occupied).min()) if occupied[0].size else math.inf
            # Walls set down before, as points: their centre, half their long side from their edge
            for wx, wy in self.placed:
                room = min(room, float(distance(np.array(wx), np.array(wy))) - half_y)
            unseen = int(np.count_nonzero(distance(*unknown) < margin)) if unknown[0].size else 0
            sides.append((side, room, unseen))
        free = [entry for entry in sides if entry[1] >= margin]
        report = ', '.join((f'{side} {room:.2f} m' if math.isfinite(room) else f'{side} more than {radius:.2f} m')
                           + (f' ({unseen} unknown cells)' if unseen else '')
                           for side, room, unseen in sides)
        if not free:
            self.error(f'No room to set the wall down on either side of the base (closest obstacle: {report})')
            return None
        preferred = self.param('deposit_side')
        side = min(free, key=lambda e: (e[2] > 0, -min(e[1], self.param('deposit_room')), e[0] != preferred))[0]
        self.info(f'Deposit on the {side} (closest obstacle: {report})')
        return side

    def wall_face(self):
        """The face of the wall in front of the aligned base, from the last scan: (x, y) in the base frame, or None.
        The segment of the scan closest to the point target_distance ahead of the base, within the tolerances of the
        alignment."""
        msg = self.segments_msg
        if msg is None:
            return None
        faces = [(p.position.x, p.position.y) for p in msg.poses]
        faces = [f for f in faces if math.hypot(f[0] - self.param('target_distance'), f[1]) < 0.3]
        return min(faces, key=lambda f: math.hypot(f[0] - self.param('target_distance'), f[1]), default=None)

    def wall_lifted(self, face):
        """True if the wall is no longer in the scan where its face was (face: (x, y) in the base frame, which has
        not moved since). The lidar sees 0.22 m above the floor, and the lifted wall is higher: a wall still there
        was not lifted (magnet that did not hold, wall slipped off). Waits for a scan taken after the lift."""
        since = self.get_clock().now()
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            msg = self.segments_msg
            if msg is not None and Time.from_msg(msg.header.stamp) > since:
                distance = self.param('lift_check_distance')
                return not any(math.hypot(p.position.x - face[0], p.position.y - face[1]) < distance
                               for p in msg.poses)
        self.warn('No scan after the lift: the lift is not checked')
        return True

    def let_go(self):
        """After a failed pick-up: releases the gripper and brings the arm back to the observation pose, to see the wall
        again. True if the arm got there. The detach request is sent anyway (magnet_gripper.py ignores it if no wall is
        held): the state 'attached' may arrive here a moment after the attach step has ended. Waits for 'detached',
        at most 3 s (none comes if nothing was held)."""
        self.detach_publisher.publish(Empty())
        deadline = time.monotonic() + 3.0
        while self.gripper_state != 'detached' and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        return self.move_arm('observation')

    def pick_up(self):
        """approach, grasp, attach and lift, then the check that the wall left the floor. True if the wall is up.
        approach and grasp may succeed at a later attempt: marker detected a moment after the motion, wall moved (the
        grasp step makes a new approach and ends with success false)."""
        face = self.wall_face()
        if face is None:
            self.warn('Wall face not in the scan: the lift will not be checked')
        for command in ('approach', 'grasp'):
            for _ in range(self.param('retries')):
                if self.grasp_step(command):
                    break
                time.sleep(1.0)
            else:
                return False
        if not (self.grasp_step('attach') and self.grasp_step('lift')):
            return False
        if face is not None and not self.wall_lifted(face):
            self.warn('The wall is still on the floor after the lift (still in the scan)')
            return False
        if face is not None:
            self.info('Wall lifted: no longer in the scan')
        return True

    def remove_wall(self):
        """Side of the deposit, observation pose, pick-up (repeated if the wall is not lifted), deposit, arm back to
        the travel pose. True if the wall was removed."""
        side = self.deposit_side()
        if side is None:
            return False
        if not self.move_arm('observation'):
            return False
        retries = self.param('retries')
        for attempt in range(1, retries + 1):
            if self.pick_up():
                break
            if attempt == retries or not self.let_go():
                self.error(f'Wall not picked up after {attempt} attempts')
                return False
            self.warn(f'Pick-up failed (attempt {attempt} of {retries}): grasp again')
        for command in ('place', 'lower'):
            if not self.grasp_step(command, side if command == 'place' else ''):
                return False
        # The wall is under the grasp point, about to be set down: where it will stay, in the map frame
        try:
            place = self.tf_buffer.lookup_transform('map', 'arm_grasp_point', Time()).transform.translation
        except TransformException as e:
            self.error(f'Deposit position not available: {e}')
            return False
        if not self.grasp_step('release'):
            return False
        # arm to the travel pose before the base moves again, through the observation pose: the straight line from the
        # deposit passes close to the shoulder singularity (joint speeds above the limits of the UR5e)
        if not (self.move_arm('observation') and self.move_arm('travel')):
            return False
        self.wall_placed(place.x, place.y)
        self.info(f'Wall set down at ({place.x:.2f}, {place.y:.2f}) in the map frame')
        return True

    def navigate_to(self, goal):
        """navigate, with a new goal if it fails. In an unknown environment Nav2 may give up before the camera has seen
        the wall (e.g. the planner fails at a corner while the map is being corrected)."""
        for attempt in range(1, self.param('retries') + 1):
            outcome, base = self.navigate(goal)
            if outcome != 'failed':
                break
            self.warn(f'Navigation failed without a wall in sight (attempt {attempt} of {self.param("retries")})')
        return outcome, base

    def clear_passage(self, obstacle, base):
        """Base in front of the wall at obstacle (map frame), then wall removed. True if the passage is clear."""
        # In an unknown environment the base stops as soon as the scan and the camera see the wall, up to wall_range
        # away. As in Basiri et al. the laser alignment starts within align_range of the wall (2 m in the paper);
        # farther, Nav2 brings the base to a waypoint in front of the wall first. If it cannot (e.g. no room to turn
        # next to a wall) the laser alignment starts from where the base is. The alignment is given the position of the
        # wall, to find it in the scan wherever it is
        hint = None
        if self.param('obstacle_check') == 'camera':
            hint = obstacle
            if math.hypot(obstacle[0] - base[0], obstacle[1] - base[1]) > self.param('align_range'):
                if self.go_to(self.approach_pose(obstacle, base)):
                    self.info('Base in front of the wall')
                else:
                    self.warn('Approach with Nav2 failed: laser alignment from here')
            # The lidar sees only the half plane in front of the base: turn towards the wall first, in case a recovery
            # of Nav2 (spin) has left it behind
            self.face(hint)
        if not self.align(hint):
            self.error('Mission failed: alignment')
            return False
        if not self.remove_wall():
            self.error('Mission failed: wall removal')
            return False
        return True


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
        if coordinator.scan_around(scan_angle):
            coordinator.info(f'Initial scan completed ({elapsed():.1f} s)')
        else:
            coordinator.warn('Initial scan not completed: navigation with what the lidar has seen')

    # 1-5. Navigation until the passage is found blocked, wall removed, navigation again, until the goal is reached
    removed = 0
    while True:
        outcome, base = coordinator.navigate_to(goal)
        if outcome == 'reached':
            break
        if outcome == 'failed':
            coordinator.error('Mission failed: navigation')
            return
        coordinator.warn('Path to the goal blocked: goal canceled')
        obstacle = coordinator.check_obstacle()
        if obstacle is None:
            # Saved map: a recovery of Nav2 without a new obstacle. Before any removal the cause is unknown; after it
            # Nav2 goes on with its recoveries, e.g. to leave the passage with the wall set down next to the base
            if removed > 0 and coordinator.go_to(goal):
                break
            coordinator.error('Mission failed: no removable obstacle found')
            return
        if removed == coordinator.param('max_walls'):
            coordinator.error(f'Mission failed: passage still blocked after {removed} walls')
            return
        distance = math.hypot(obstacle[0] - base[0], obstacle[1] - base[1])
        coordinator.info(f'Obstacle {removed + 1} at ({obstacle[0]:.2f}, {obstacle[1]:.2f}) in the map frame, '
                         f'{distance:.2f} m from the base ({elapsed():.1f} s)')
        if not coordinator.clear_passage(obstacle, base):
            return
        removed += 1
        coordinator.info(f'Wall {removed} removed ({elapsed():.1f} s)')

        # The wall is no longer in the passage: clear it from the costmaps. With SLAM the costmaps hold only what the
        # lidar sees (no static layer, husky_navigation.launch.py), so the passage is free in them as soon as the lidar
        # sees it, although the base stood still during the removal
        coordinator.clearAllCostmaps()
    coordinator.info(f'Mission completed in {elapsed():.1f} s, walls removed: {removed}')


def main():
    rclpy.init()
    coordinator = MissionCoordinator()
    run(coordinator)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
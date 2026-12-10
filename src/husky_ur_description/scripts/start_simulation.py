#! /usr/bin/env python3
"""Starts the simulation, paused at launch, only when the robot is ready (phase 6.4).

In place of the spawners of controller_manager and of a start after a fixed time. A spawner whose first request gets no
answer (it may be lost while the nodes are still discovering each other) tries again only after its timeout, 30 s: the
simulation had started in the meantime, and the arm, without torques, had fallen. Here nothing depends on time:
1. the controllers are loaded and configured, looking at their state after every request, so a lost answer is harmless;
2. the walls, attached to the gripper as soon as the robot is spawned, are detached;
3. the activation is requested, then the simulation is started: the controllers are activated at its first step.
"""

import subprocess
import time

from controller_manager_msgs.srv import ConfigureController, ListControllers, LoadController, SwitchController
import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty, String


class SimulationStarter(Node):

    def __init__(self):
        super().__init__('simulation_starter')
        self.declare_parameter('world', 'arena')
        self.declare_parameter('walls', ['wall_1'])
        self.declare_parameter('controllers', ['joint_state_broadcaster'])
        self.declare_parameter('timeout', 60.0)          # s, real time, for each phase
        self.controllers = self.get_parameter('controllers').value
        self.service_clients = {
            name: self.create_client(service, f'/controller_manager/{name}')
            for name, service in (('list_controllers', ListControllers), ('load_controller', LoadController),
                                  ('configure_controller', ConfigureController),
                                  ('switch_controller', SwitchController))}
        self.detached = set()
        self.detach_publishers = {}
        for wall in self.get_parameter('walls').value:
            self.detach_publishers[wall] = self.create_publisher(Empty, f'/arm/gripper/{wall}/detach', 10)
            self.create_subscription(String, f'/arm/gripper/{wall}/state',
                                     lambda msg, wall=wall: self.state_callback(wall, msg), 10)

    def state_callback(self, wall, msg):
        if msg.data == 'detached':
            self.detached.add(wall)

    def call(self, name, request):
        """Answer of a service of controller_manager, or None if it does not arrive within 2 s."""
        client = self.service_clients[name]
        if not client.wait_for_service(timeout_sec=2.0):
            return None
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
        return future.result() if future.done() else None

    def wait_until(self, step):
        """Repeats step until it returns True. False after timeout seconds."""
        end = time.monotonic() + self.get_parameter('timeout').value
        while time.monotonic() < end:
            if step():
                return True
            rclpy.spin_once(self, timeout_sec=0.2)
        return False

    def states(self):
        answer = self.call('list_controllers', ListControllers.Request())
        return None if answer is None else {c.name: c.state for c in answer.controller}

    def configure(self):
        """One request for the first controller not configured yet. True when all of them are."""
        states = self.states()
        if states is None:
            return False
        for name in self.controllers:
            if name not in states:
                self.call('load_controller', LoadController.Request(name=name))
                return False
            if states[name] == 'unconfigured':
                self.call('configure_controller', ConfigureController.Request(name=name))
                return False
        return True

    def detach(self):
        """Detach request to the walls still attached. True when there are none."""
        for wall, publisher in self.detach_publishers.items():
            if wall not in self.detached:
                publisher.publish(Empty())
        return len(self.detached) == len(self.detach_publishers)

    def unpause(self):
        world = self.get_parameter('world').value
        answer = subprocess.run(
            ['ign', 'service', '-s', f'/world/{world}/control', '--reqtype', 'ignition.msgs.WorldControl',
             '--reptype', 'ignition.msgs.Boolean', '--timeout', '3000', '--req', 'pause: false'],
            capture_output=True, text=True)
        return 'data: true' in answer.stdout

    def active(self):
        states = self.states()
        return states is not None and all(states.get(name) == 'active' for name in self.controllers)

    def run(self):
        """True if the simulation runs with the controllers active."""
        log = self.get_logger()
        if not self.wait_until(self.configure):
            log.error('Simulation not started: controllers not configured')
            return False
        if not self.wait_until(self.detach):
            log.error('Simulation not started: walls not detached from the gripper')
            return False
        switch = self.service_clients['switch_controller']
        if not switch.wait_for_service(timeout_sec=self.get_parameter('timeout').value):
            log.error('Simulation not started: controllers cannot be activated')
            return False
        # The answer comes after the first simulation step: the request is sent, not waited for
        request = SwitchController.Request(
            activate_controllers=self.controllers, strictness=SwitchController.Request.STRICT)
        request.timeout.sec = 20
        future = switch.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=1.0)
        if not self.wait_until(self.unpause):
            log.error('Simulation not started: no answer from Gazebo')
            return False
        if not self.wait_until(self.active):
            log.error('Simulation started, but the controllers are not active')
            return False
        log.info('Simulation started, controllers active')
        return True


def main():
    rclpy.init()
    success = SimulationStarter().run()
    rclpy.shutdown()
    return 0 if success else 1


if __name__ == '__main__':
    raise SystemExit(main())

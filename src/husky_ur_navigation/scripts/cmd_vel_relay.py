#!/usr/bin/env python3
"""Relay of the Nav2 velocity commands to the Husky base.

Nav2 publishes on /cmd_vel; the diff_drive_controller of the Husky listens on /platform/cmd_vel_unstamped.
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


class CmdVelRelay(Node):

    def __init__(self):
        super().__init__('cmd_vel_relay')
        self.publisher = self.create_publisher(Twist, '/platform/cmd_vel_unstamped', 10)
        self.subscription = self.create_subscription(Twist, '/cmd_vel', self.relay, 10)

    def relay(self, msg):
        self.publisher.publish(msg)


def main():
    rclpy.init()
    rclpy.spin(CmdVelRelay())
    rclpy.shutdown()


if __name__ == '__main__':
    main()
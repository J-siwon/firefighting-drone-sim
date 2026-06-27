#!/usr/bin/env python3
# Copyright 2026 team1-1a
# Licensed under the Apache License, Version 2.0
"""
flight_demo
===========
Phase 1 sanity check (no camera, no AI): publishes /cmd_vel to make the kinematic
drone take off and fly forward, proving the VelocityControl + ros_gz bridge works.

Sequence: climb 3 s -> hover 1 s -> forward 4 s -> stop.
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


class FlightDemo(Node):

    def __init__(self):
        super().__init__('flight_demo')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.t = 0.0
        self.dt = 0.1
        self.timer = self.create_timer(self.dt, self.tick)
        self.get_logger().info('flight_demo: climb -> hover -> forward')

    def tick(self):
        self.t += self.dt
        cmd = Twist()
        if self.t < 3.0:
            cmd.linear.z = 0.7          # climb
        elif self.t < 4.0:
            pass                        # hover
        elif self.t < 8.0:
            cmd.linear.x = 1.0          # forward
        else:
            self.pub.publish(Twist())   # stop
            self.get_logger().info('flight_demo done')
            self.timer.cancel()
            return
        self.pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = FlightDemo()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

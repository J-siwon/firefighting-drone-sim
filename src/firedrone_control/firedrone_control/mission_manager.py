#!/usr/bin/env python3
# Copyright 2026 team1-1a
# Licensed under the Apache License, Version 2.0
"""
mission_manager
===============
Phase 4 brain. A small state machine that runs the whole mission:

  SEARCH  -> rotate until the fire is detected reliably
  APPROACH-> let drone_controller center + close in until "aimed"
  SPRAY   -> hold position, turn water on, wait until extinguished
  DONE    -> water off, hover

It coordinates the other nodes purely through topics (loose coupling):
  publishes /controller/mode (String) -> drives drone_controller
  publishes /spray (Bool)            -> water on/off (+ hit logic in spray_controller)
  subscribes /fire_target, /aimed, /fire_state
"""

import rclpy
from rclpy.node import Node

from std_msgs.msg import String, Bool
from nav_msgs.msg import Odometry
from firedrone_msgs.msg import FireDetection, FireState


class MissionManager(Node):

    def __init__(self):
        super().__init__('mission_manager')

        self.declare_parameter('detect_conf', 0.2)
        self.declare_parameter('detect_frames', 5)   # consecutive frames to confirm
        self.declare_parameter('aim_frames', 8)      # consecutive "aimed" to start spray
        self.declare_parameter('takeoff_alt', 6.0)   # climb to fire altitude first

        self.state = 'TAKEOFF'
        self.det_count = 0
        self.aim_count = 0
        self.aimed = False
        self.last_det = None
        self.fire_state = None
        self.cur_z = 0.0
        self._done_logged = False

        self.create_subscription(FireDetection, '/fire_target', self.on_det, 10)
        self.create_subscription(Bool, '/aimed', self.on_aimed, 10)
        self.create_subscription(FireState, '/fire_state', self.on_state, 10)
        self.create_subscription(Odometry, '/model/firedrone/odometry', self.on_odom, 10)

        self.pub_mode = self.create_publisher(String, '/controller/mode', 10)
        self.pub_spray = self.create_publisher(Bool, '/spray', 10)
        self.pub_state_str = self.create_publisher(String, '/mission/state', 10)

        self.timer = self.create_timer(0.1, self.tick)  # 10 Hz
        self.get_logger().info('mission_manager started (state=SEARCH)')

    def on_det(self, msg):
        self.last_det = msg

    def on_aimed(self, msg):
        self.aimed = msg.data

    def on_state(self, msg):
        self.fire_state = msg

    def on_odom(self, msg):
        self.cur_z = msg.pose.pose.position.z

    def _set_state(self, new):
        if new != self.state:
            self.get_logger().info(f'STATE: {self.state} -> {new}')
            self.state = new

    def tick(self):
        conf = self.get_parameter('detect_conf').value
        detected = self.last_det is not None and self.last_det.detected \
            and self.last_det.confidence >= conf

        mode = 'HOLD'
        spray = False

        if self.state == 'TAKEOFF':
            mode = 'TAKEOFF'
            if self.cur_z >= self.get_parameter('takeoff_alt').value - 0.3:
                self._set_state('SEARCH')

        elif self.state == 'SEARCH':
            mode = 'SEARCH'
            self.det_count = self.det_count + 1 if detected else 0
            if self.det_count >= self.get_parameter('detect_frames').value:
                self.aim_count = 0
                self._set_state('APPROACH')

        elif self.state == 'APPROACH':
            mode = 'APPROACH'
            self.aim_count = self.aim_count + 1 if self.aimed else 0
            if self.aim_count >= self.get_parameter('aim_frames').value:
                self._set_state('SPRAY')

        elif self.state == 'SPRAY':
            mode = 'HOLD'        # stop moving, keep current aim
            spray = True
            if self.fire_state is not None and self.fire_state.extinguished:
                self._set_state('DONE')

        elif self.state == 'DONE':
            mode = 'HOLD'
            spray = False
            if not self._done_logged:
                self.get_logger().info('🔥 화재 진화 완료! Mission complete.')
                self._done_logged = True

        self.pub_mode.publish(String(data=mode))
        self.pub_spray.publish(Bool(data=spray))
        self.pub_state_str.publish(String(data=self.state))


def main(args=None):
    rclpy.init(args=args)
    node = MissionManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

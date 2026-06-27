#!/usr/bin/env python3
# Copyright 2026 team1-1a
# Licensed under the Apache License, Version 2.0
"""
drone_controller
================
Phase 3 control node. Image-based visual servoing: keep the fire centered in the
camera and approach to a standoff distance, then report "aimed".

Why image-based (not 3D geometry)? With a single camera we don't know true depth,
so for Phase 1/3 we steer using PIXEL errors (P-control). This is robust and easy
to understand. The drone is kinematic (VelocityControl), so cmd_vel directly moves it.

Modes (from /controller/mode, std_msgs/String): IDLE | SEARCH | APPROACH | HOLD
Subscribes:
  /controller/mode      std_msgs/String
  /fire_target          firedrone_msgs/FireDetection
  /camera/camera_info   sensor_msgs/CameraInfo  (for image size; fallback 640x480)
Publishes:
  /cmd_vel              geometry_msgs/Twist   (bridged to Gazebo)
  /aimed                std_msgs/Bool         (true when centered + at standoff)
"""

import rclpy
from rclpy.node import Node

from std_msgs.msg import String, Bool
from sensor_msgs.msg import CameraInfo
from geometry_msgs.msg import Twist
from firedrone_msgs.msg import FireDetection


class DroneController(Node):

    def __init__(self):
        super().__init__('drone_controller')

        # gains / limits
        self.declare_parameter('k_yaw', 0.8)
        self.declare_parameter('k_alt', 0.6)
        self.declare_parameter('forward_speed', 0.8)
        self.declare_parameter('search_yaw', 0.3)
        self.declare_parameter('takeoff_speed', 1.0)
        self.declare_parameter('center_tol', 0.08)     # normalized pixel tolerance
        self.declare_parameter('target_area_frac', 0.06)  # bbox/image area at standoff

        self.img_w = 640
        self.img_h = 480
        self.mode = 'IDLE'
        self.last_det = None

        self.create_subscription(String, '/controller/mode', self.on_mode, 10)
        self.create_subscription(FireDetection, '/fire_target', self.on_det, 10)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_info, 10)

        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_aimed = self.create_publisher(Bool, '/aimed', 10)

        # control loop at 20 Hz
        self.timer = self.create_timer(0.05, self.update)
        self.get_logger().info('drone_controller started (mode=IDLE)')

    def on_mode(self, msg: String):
        if msg.data != self.mode:
            self.get_logger().info(f'mode: {self.mode} -> {msg.data}')
        self.mode = msg.data

    def on_info(self, msg: CameraInfo):
        if msg.width > 0 and msg.height > 0:
            self.img_w, self.img_h = msg.width, msg.height

    def on_det(self, msg: FireDetection):
        self.last_det = msg

    def update(self):
        cmd = Twist()
        aimed = False
        det = self.last_det

        if self.mode == 'TAKEOFF':
            # climb straight up to reach the fire's altitude before searching
            cmd.linear.z = self.get_parameter('takeoff_speed').value

        elif self.mode == 'SEARCH':
            # slowly rotate until the detector finds fire
            cmd.angular.z = self.get_parameter('search_yaw').value

        elif self.mode == 'APPROACH' and det is not None and det.detected:
            # normalized pixel errors in [-1, 1]
            eu = (det.center_u - self.img_w / 2.0) / (self.img_w / 2.0)
            ev = (det.center_v - self.img_h / 2.0) / (self.img_h / 2.0)
            area_frac = (det.bbox_width * det.bbox_height) / float(self.img_w * self.img_h)

            # yaw to center horizontally, climb/descend to center vertically
            cmd.angular.z = -self.get_parameter('k_yaw').value * eu
            cmd.linear.z = -self.get_parameter('k_alt').value * ev

            tol = self.get_parameter('center_tol').value
            centered = abs(eu) < tol and abs(ev) < tol
            target = self.get_parameter('target_area_frac').value

            if area_frac < target:
                # move forward only once roughly centered (avoid overshoot)
                if abs(eu) < 0.25:
                    cmd.linear.x = self.get_parameter('forward_speed').value
            else:
                cmd.linear.x = 0.0

            aimed = centered and area_frac >= target

        elif self.mode == 'APPROACH':
            # asked to approach but fire not currently visible -> gentle search
            cmd.angular.z = self.get_parameter('search_yaw').value

        # HOLD / IDLE -> zero cmd (hover in place, gravity is off)

        self.pub_cmd.publish(cmd)
        self.pub_aimed.publish(Bool(data=aimed))


def main(args=None):
    rclpy.init(args=args)
    node = DroneController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

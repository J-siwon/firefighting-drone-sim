#!/usr/bin/env python3
# Copyright 2026 team1-1a
# Licensed under the Apache License, Version 2.0
"""
drone_controller  (DYNAMICS branch)
===================================
Image-based visual servoing + ALTITUDE & POSITION HOLD for the dynamics
(X3 multicopter) drone.

The multicopter is flown by a VELOCITY controller which (unlike the kinematic
VelocityControl) does NOT hold position by itself -> commanding zero velocity still
lets it drift. So here we close position loops on odometry:
  - altitude hold: P-control on z (reaches the fire height and stays there);
  - horizontal hold: P-control on world (x, y), rotated into the BODY frame
    (the controller's twist linear velocity is body-relative -- measured), so the
    drone keeps its spot even while yawing.
APPROACH instead uses pixel-error servoing to aim and fly toward the fire.

Modes (/controller/mode): IDLE | TAKEOFF | SEARCH | APPROACH | HOLD
Subscribes: /controller/mode, /fire_target, /camera/camera_info,
            /model/firedrone/odometry
Publishes : /cmd_vel (Twist, bridged to the multicopter controller), /aimed (Bool)
"""

import math

import rclpy
from rclpy.node import Node

from std_msgs.msg import String, Bool
from sensor_msgs.msg import CameraInfo
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from firedrone_msgs.msg import FireDetection


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class DroneController(Node):

    def __init__(self):
        super().__init__('drone_controller')

        self.declare_parameter('k_yaw', 0.8)
        self.declare_parameter('k_alt_img', 0.5)          # APPROACH vertical aim gain
        self.declare_parameter('forward_speed', 1.0)
        self.declare_parameter('search_yaw', 0.4)
        self.declare_parameter('center_tol', 0.08)
        self.declare_parameter('target_area_frac', 0.06)
        self.declare_parameter('takeoff_alt', 6.0)
        self.declare_parameter('kp_alt', 1.2)             # altitude-hold gain
        self.declare_parameter('max_climb', 2.0)          # m/s
        self.declare_parameter('kp_pos', 0.8)             # horizontal position-hold gain
        self.declare_parameter('max_horiz', 1.5)          # m/s

        self.img_w, self.img_h = 640, 480
        self.mode = 'IDLE'
        self.last_det = None
        self.cur_x = self.cur_y = self.cur_z = 0.0
        self.cur_yaw = 0.0
        self.home_x = self.home_y = None    # spot to hold during TAKEOFF/SEARCH
        self.hold_x = self.hold_y = None     # spot captured when entering HOLD
        self.hold_alt = None

        self.create_subscription(String, '/controller/mode', self.on_mode, 10)
        self.create_subscription(FireDetection, '/fire_target', self.on_det, 10)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_info, 10)
        self.create_subscription(Odometry, '/model/firedrone/odometry', self.on_odom, 10)

        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_aimed = self.create_publisher(Bool, '/aimed', 10)

        self.timer = self.create_timer(0.05, self.update)  # 20 Hz, continuous commands
        self.get_logger().info('drone_controller (dynamics: alt + pos hold) started')

    def on_mode(self, msg: String):
        if msg.data != self.mode:
            self.get_logger().info(f'mode: {self.mode} -> {msg.data}')
            if msg.data == 'HOLD':   # freeze the current spot to hover on
                self.hold_x, self.hold_y, self.hold_alt = self.cur_x, self.cur_y, self.cur_z
        self.mode = msg.data

    def on_info(self, msg: CameraInfo):
        if msg.width > 0 and msg.height > 0:
            self.img_w, self.img_h = msg.width, msg.height

    def on_det(self, msg: FireDetection):
        self.last_det = msg

    def on_odom(self, msg: Odometry):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.cur_x, self.cur_y, self.cur_z = p.x, p.y, p.z
        # yaw from quaternion (z-up)
        self.cur_yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                  1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        if self.home_x is None:
            self.home_x, self.home_y = p.x, p.y

    def _alt_hold(self, target):
        kp = self.get_parameter('kp_alt').value
        mc = self.get_parameter('max_climb').value
        return clamp(kp * (target - self.cur_z), -mc, mc)

    def _pos_hold(self, tx, ty):
        """Hold world position (tx, ty) -> (vx, vy) in the BODY frame."""
        kp = self.get_parameter('kp_pos').value
        mh = self.get_parameter('max_horiz').value
        ex, ey = tx - self.cur_x, ty - self.cur_y         # world error
        c, s = math.cos(self.cur_yaw), math.sin(self.cur_yaw)
        vx = c * ex + s * ey                              # rotate into body frame
        vy = -s * ex + c * ey
        return clamp(kp * vx, -mh, mh), clamp(kp * vy, -mh, mh)

    def update(self):
        cmd = Twist()
        aimed = False
        det = self.last_det
        takeoff_alt = self.get_parameter('takeoff_alt').value
        hx = self.home_x if self.home_x is not None else 0.0
        hy = self.home_y if self.home_y is not None else 0.0

        if self.mode == 'TAKEOFF':
            cmd.linear.z = self._alt_hold(takeoff_alt)
            cmd.linear.x, cmd.linear.y = self._pos_hold(hx, hy)   # don't drift off the pad

        elif self.mode == 'SEARCH':
            cmd.linear.z = self._alt_hold(takeoff_alt)
            cmd.linear.x, cmd.linear.y = self._pos_hold(hx, hy)   # hold spot while...
            cmd.angular.z = self.get_parameter('search_yaw').value  # ...rotating

        elif self.mode == 'APPROACH' and det is not None and det.detected:
            eu = (det.center_u - self.img_w / 2.0) / (self.img_w / 2.0)
            ev = (det.center_v - self.img_h / 2.0) / (self.img_h / 2.0)
            area_frac = (det.bbox_width * det.bbox_height) / float(self.img_w * self.img_h)

            cmd.angular.z = -self.get_parameter('k_yaw').value * eu
            cmd.linear.z = -self.get_parameter('k_alt_img').value * ev  # aim vertically

            tol = self.get_parameter('center_tol').value
            centered = abs(eu) < tol and abs(ev) < tol
            target = self.get_parameter('target_area_frac').value
            if area_frac < target and abs(eu) < 0.25:
                cmd.linear.x = self.get_parameter('forward_speed').value  # body-forward
            aimed = centered and area_frac >= target

        elif self.mode == 'APPROACH':
            cmd.linear.z = self._alt_hold(takeoff_alt)
            cmd.linear.x, cmd.linear.y = self._pos_hold(hx, hy)
            cmd.angular.z = self.get_parameter('search_yaw').value

        elif self.mode == 'HOLD':
            tx = self.hold_x if self.hold_x is not None else hx
            ty = self.hold_y if self.hold_y is not None else hy
            cmd.linear.z = self._alt_hold(self.hold_alt if self.hold_alt is not None
                                          else takeoff_alt)
            cmd.linear.x, cmd.linear.y = self._pos_hold(tx, ty)

        # IDLE -> all zero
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

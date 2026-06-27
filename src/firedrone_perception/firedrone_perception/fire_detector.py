#!/usr/bin/env python3
# Copyright 2026 team1-1a
# Licensed under the Apache License, Version 2.0
"""
fire_detector
=============
Phase 2 perception node. Subscribes to the drone camera image, finds the fire by
HSV color (bright orange/red), and publishes a FireDetection on /fire_target.

The OUTPUT contract (/fire_target : firedrone_msgs/FireDetection) is intentionally
fixed so that in Phase 5 we can swap this HSV backend for a YOLOv5 backend WITHOUT
changing any downstream node (controller / mission_manager).

Subscribes:
  /camera/image        sensor_msgs/Image
  /camera/camera_info  sensor_msgs/CameraInfo   (optional; for bearing estimate)
Publishes:
  /fire_target              firedrone_msgs/FireDetection
  /fire_detector/debug_image sensor_msgs/Image  (bbox drawn, for rqt_image_view)
"""

import math

import numpy as np
import cv2

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import Vector3
from cv_bridge import CvBridge

from firedrone_msgs.msg import FireDetection


class FireDetector(Node):

    def __init__(self):
        super().__init__('fire_detector')

        # --- parameters (tunable without editing code) ---
        self.declare_parameter('hue_low', 5)      # orange/red lower hue
        self.declare_parameter('hue_high', 30)
        self.declare_parameter('sat_min', 120)
        self.declare_parameter('val_min', 150)
        self.declare_parameter('min_area', 150)   # ignore tiny blobs (px^2)
        self.declare_parameter('publish_debug', True)

        self.bridge = CvBridge()
        self.cam_info = None

        self.sub_img = self.create_subscription(
            Image, '/camera/image', self.on_image, 10)
        self.sub_info = self.create_subscription(
            CameraInfo, '/camera/camera_info', self.on_info, 10)

        self.pub_target = self.create_publisher(FireDetection, '/fire_target', 10)
        self.pub_debug = self.create_publisher(Image, '/fire_detector/debug_image', 10)

        self.get_logger().info('fire_detector (HSV) started, waiting for /camera/image')

    def on_info(self, msg: CameraInfo):
        self.cam_info = msg

    def _bearing(self, u, v):
        """Back-project a pixel to a unit ray in the camera optical frame."""
        if self.cam_info is None or self.cam_info.k[0] == 0.0:
            return Vector3(x=0.0, y=0.0, z=1.0)
        fx, fy = self.cam_info.k[0], self.cam_info.k[4]
        cx, cy = self.cam_info.k[2], self.cam_info.k[5]
        x = (u - cx) / fx
        y = (v - cy) / fy
        z = 1.0
        n = math.sqrt(x * x + y * y + z * z)
        return Vector3(x=x / n, y=y / n, z=z / n)

    def on_image(self, msg: Image):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f'cv_bridge failed: {e}')
            return

        p = self.get_parameter
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        lower = np.array([p('hue_low').value, p('sat_min').value, p('val_min').value])
        upper = np.array([p('hue_high').value, 255, 255])
        mask = cv2.inRange(hsv, lower, upper)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL,
                                       cv2.CHAIN_APPROX_SIMPLE)

        out = FireDetection()
        out.header = msg.header
        out.detected = False
        out.confidence = 0.0

        if contours:
            largest = max(contours, key=cv2.contourArea)
            area = cv2.contourArea(largest)
            if area >= p('min_area').value:
                x, y, w, h = cv2.boundingRect(largest)
                cu, cv_ = x + w // 2, y + h // 2
                img_area = float(frame.shape[0] * frame.shape[1])
                out.detected = True
                out.confidence = float(min(1.0, area / (0.10 * img_area)))
                out.bbox_x, out.bbox_y = int(x), int(y)
                out.bbox_width, out.bbox_height = int(w), int(h)
                out.center_u, out.center_v = int(cu), int(cv_)
                out.bearing = self._bearing(cu, cv_)

                if p('publish_debug').value:
                    cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 255, 0), 2)
                    cv2.circle(frame, (cu, cv_), 4, (0, 0, 255), -1)

        self.pub_target.publish(out)

        if p('publish_debug').value:
            dbg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
            dbg.header = msg.header
            self.pub_debug.publish(dbg)


def main(args=None):
    rclpy.init(args=args)
    node = FireDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

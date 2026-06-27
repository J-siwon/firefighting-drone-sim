#!/usr/bin/env python3
# Copyright 2026 team1-1a
# Licensed under the Apache License, Version 2.0
"""
spray_controller
================
Phase 4 node. Decides whether the water actually HITS the fire and tracks the
fire's "health" until extinguished. No fluid dynamics: a geometric/visual hit
model suitable for Phase 1.

Hit model (physics-free):
  hit = spray_on AND fire_detected AND fire is well-centered (proxy for "aimed")
While hit is true, health decreases; at health <= 0 the fire is extinguished.

The actual water particles are toggled in Gazebo by bridging /spray (std_msgs/Bool)
to the emitter's gz topic (see bringup launch). This node consumes /spray only to
run the hit logic and publish the fire state.

Subscribes:
  /spray         std_msgs/Bool
  /fire_target   firedrone_msgs/FireDetection
  /camera/camera_info sensor_msgs/CameraInfo (image size; fallback 640x480)
Publishes:
  /fire_state    firedrone_msgs/FireState
"""

import rclpy
from rclpy.node import Node

import subprocess

from std_msgs.msg import Bool
from sensor_msgs.msg import CameraInfo
from geometry_msgs.msg import Point
from firedrone_msgs.msg import FireDetection, FireState


class SprayController(Node):

    def __init__(self):
        super().__init__('spray_controller')

        self.declare_parameter('initial_health', 100.0)
        self.declare_parameter('spray_duration', 3.0)     # seconds of spraying to extinguish
        self.declare_parameter('hit_center_tol', 0.15)    # normalized
        self.declare_parameter('fire_x', 8.0)             # known fire world pos (info only)
        self.declare_parameter('fire_y', 0.0)
        self.declare_parameter('fire_z', 6.0)
        self.declare_parameter('world_name', 'fire_world')
        self.declare_parameter('fire_model', 'fire_source')
        self.declare_parameter('water_topic', '/model/firedrone/water_jet/cmd')
        # spray recoil/shake (dynamics only; no-op on the kinematic world)
        self.declare_parameter('recoil_enable', False)
        self.declare_parameter('recoil_model', 'firedrone_dyn')
        self.declare_parameter('recoil_force', 20.0)    # N, backward (-x)
        self.declare_parameter('recoil_torque', 3.0)    # Nm, alternating -> shake

        self.health = self.get_parameter('initial_health').value
        self.spray_on = False
        self.last_det = None
        self.img_w, self.img_h = 640, 480
        self.last_time = self.get_clock().now()
        self._removed = False     # fire model removed from the sim yet?
        self.spray_elapsed = 0.0  # accumulated seconds of effective spraying
        self.water_on = False     # is the water emitter currently emitting?
        self.manual_stop = False  # operator pressed the spray STOP button
        self._reassert = 0        # tick counter to periodically re-assert emitter state
        self._tick = 0            # tick counter for recoil shake alternation

        self.create_subscription(Bool, '/spray', self.on_spray, 10)
        self.create_subscription(Bool, '/spray/stop', self.on_stop, 10)
        self.create_subscription(FireDetection, '/fire_target', self.on_det, 10)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_info, 10)
        self.pub_state = self.create_publisher(FireState, '/fire_state', 10)

        self.timer = self.create_timer(0.1, self.update)  # 10 Hz
        self.get_logger().info('spray_controller started (health=%.0f)' % self.health)

    def on_spray(self, msg: Bool):
        self.spray_on = msg.data

    def on_stop(self, msg: Bool):
        """Manual STOP button: True halts the water immediately, False resumes."""
        if msg.data != self.manual_stop:
            self.get_logger().info('🛑 분사 정지' if msg.data else '▶️ 분사 재개')
        self.manual_stop = msg.data
        if self.manual_stop:
            self._apply_water(False)

    def on_det(self, msg: FireDetection):
        self.last_det = msg

    def on_info(self, msg: CameraInfo):
        if msg.width > 0 and msg.height > 0:
            self.img_w, self.img_h = msg.width, msg.height

    def _is_hitting(self):
        if not self.spray_on or self.last_det is None or not self.last_det.detected:
            return False
        eu = (self.last_det.center_u - self.img_w / 2.0) / (self.img_w / 2.0)
        ev = (self.last_det.center_v - self.img_h / 2.0) / (self.img_h / 2.0)
        tol = self.get_parameter('hit_center_tol').value
        return abs(eu) < tol and abs(ev) < tol

    def update(self):
        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds * 1e-9
        self.last_time = now

        duration = self.get_parameter('spray_duration').value
        extinguished = self._removed or self.spray_elapsed >= duration
        hitting = self._is_hitting()

        # Water visibly sprays while we are aimed at a not-yet-out fire
        # (unless the operator pressed the STOP button)
        want_water = hitting and not extinguished and not self.manual_stop
        self._apply_water(want_water)
        if want_water and self.get_parameter('recoil_enable').value:
            self._apply_recoil()

        # Accumulate effective spray time only while water is actually hitting
        if want_water:
            self.spray_elapsed += dt
        if self.spray_elapsed >= duration:
            extinguished = True

        # Health is a smooth countdown over the spray duration (for HUD/echo)
        frac = max(0.0, 1.0 - self.spray_elapsed / duration)
        self.health = 0.0 if extinguished else self.get_parameter('initial_health').value * frac

        st = FireState()
        st.header.stamp = now.to_msg()
        st.header.frame_id = 'world'
        st.health = float(self.health)
        st.extinguished = extinguished
        st.position = Point(
            x=self.get_parameter('fire_x').value,
            y=self.get_parameter('fire_y').value,
            z=self.get_parameter('fire_z').value)
        self.pub_state.publish(st)

        # On first extinguish, stop the water and remove the fire from the sim
        if extinguished and not self._removed:
            self._removed = True
            self._apply_water(False)
            self._remove_fire()

    def _apply_water(self, on: bool):
        """Turn the water emitter on/off, re-asserting periodically while on."""
        self._reassert = (self._reassert + 1) % 10
        if on != self.water_on or (on and self._reassert == 0):
            self.water_on = on
            self._publish_emitter(on)

    def _publish_emitter(self, on: bool):
        """Publish a gz.msgs.ParticleEmitter to toggle the water jet's emitting."""
        topic = self.get_parameter('water_topic').value
        flag = 'true' if on else 'false'
        cmd = ['gz', 'topic', '-t', topic, '-m', 'gz.msgs.ParticleEmitter',
               '-p', f'emitting: {{data: {flag}}}']
        try:
            subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f'water emitter 제어 실패: {e}')

    def _apply_recoil(self):
        """Apply a one-step recoil wrench (backward push + alternating torque) so the
        drone visibly shakes while spraying. Needs the ApplyLinkWrench world plugin."""
        self._tick += 1
        f = self.get_parameter('recoil_force').value
        t = self.get_parameter('recoil_torque').value
        ty = t if (self._tick % 2 == 0) else -t   # alternate -> shake
        world = self.get_parameter('world_name').value
        model = self.get_parameter('recoil_model').value
        req = (f"entity: {{name: '{model}', type: MODEL}}, "
               f"wrench: {{force: {{x: {-f}}}, torque: {{y: {ty}}}}}")
        cmd = ['gz', 'topic', '-t', f'/world/{world}/wrench',
               '-m', 'gz.msgs.EntityWrench', '-p', req]
        try:
            subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except Exception:  # noqa: BLE001
            pass

    def _remove_fire(self):
        """Call the Gazebo remove service so the fire visually disappears."""
        world = self.get_parameter('world_name').value
        model = self.get_parameter('fire_model').value
        cmd = ['gz', 'service', '-s', f'/world/{world}/remove',
               '--reqtype', 'gz.msgs.Entity', '--reptype', 'gz.msgs.Boolean',
               '--timeout', '3000',
               '--req', f'name: "{model}" type: MODEL']
        try:
            subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            self.get_logger().info(f'🔥 진화 완료 — fire model "{model}" 제거 요청')
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f'fire 제거 실패(수동 확인): {e}')


def main(args=None):
    rclpy.init(args=args)
    node = SprayController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

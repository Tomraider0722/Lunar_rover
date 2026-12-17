"""Tip-over guard: sits between whoever drives the rover (teleop, Nav2, exploration) and the
drive controller.

  /cmd_vel (TwistStamped, in)  ->  [tip_guard]  ->  /diff_drive_controller/cmd_vel (out)

It uses only what the real rover has: the IMU gravity vector.
  tilt < warn_deg            : commands pass through
  warn_deg .. stop_deg       : speed scaled down linearly (down to min_scale)
  tilt >= stop_deg           : rover stops; only a slow reverse (backing out) is allowed
  resumes below stop_deg - hysteresis_deg
Also stops the rover if commands stop arriving (command timeout), so a crashed planner or a lost
link never leaves it driving.
"""
import math

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from sensor_msgs.msg import Imu


class TipGuard(Node):

    def __init__(self):
        super().__init__('tip_guard')
        self.declare_parameter('warn_deg', 15.0)
        self.declare_parameter('stop_deg', 25.0)
        self.declare_parameter('hysteresis_deg', 5.0)
        self.declare_parameter('min_scale', 0.3)
        self.declare_parameter('reverse_scale', 0.3)
        self.declare_parameter('cmd_timeout_s', 0.5)
        self.warn = math.radians(self.get_parameter('warn_deg').value)
        self.stop = math.radians(self.get_parameter('stop_deg').value)
        self.hyst = math.radians(self.get_parameter('hysteresis_deg').value)
        self.min_scale = self.get_parameter('min_scale').value
        self.reverse_scale = self.get_parameter('reverse_scale').value
        self.timeout = self.get_parameter('cmd_timeout_s').value
        self.pitch_up = 0.0   # + = nose up
        self.roll = 0.0       # + = left side down
        self.tilted = False
        self.cmd = None
        self.cmd_time = -1e9
        self.create_subscription(Imu, '/imu', self.on_imu, 20)
        self.create_subscription(TwistStamped, '/cmd_vel', self.on_cmd, 10)
        self.pub = self.create_publisher(TwistStamped, '/diff_drive_controller/cmd_vel', 10)
        self.create_timer(0.05, self.step)  # 20 Hz
        self.get_logger().info('tip guard: slow from %.0f deg, stop at %.0f deg'
                               % (math.degrees(self.warn), math.degrees(self.stop)))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_imu(self, m):
        a = m.linear_acceleration
        n = math.sqrt(a.x * a.x + a.y * a.y + a.z * a.z)
        if n < 0.3:  # free fall / no gravity information
            return
        pitch = math.atan2(a.x, math.hypot(a.y, a.z))
        roll = math.atan2(a.y, a.z)
        k = 0.05  # low-pass: ignore wheel hops, follow slopes
        self.pitch_up += k * (pitch - self.pitch_up)
        self.roll += k * (roll - self.roll)

    def on_cmd(self, m):
        self.cmd = m
        self.cmd_time = self.now()

    def tilt(self):
        return max(abs(self.pitch_up), abs(self.roll))

    def step(self):
        out = TwistStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'base_link'
        t = self.tilt()
        if self.tilted and t < self.stop - self.hyst:
            self.tilted = False
            self.get_logger().info('tilt back to %.0f deg: driving allowed' % math.degrees(t))
        elif not self.tilted and t >= self.stop:
            self.tilted = True
            self.get_logger().warn('tilt %.0f deg >= limit: stopped (reverse only)'
                                   % math.degrees(t))
        fresh = self.cmd is not None and self.now() - self.cmd_time < self.timeout
        if fresh:
            vx = self.cmd.twist.linear.x
            wz = self.cmd.twist.angular.z
            if self.tilted:
                # no forward motion, no turning on a dangerous slope; back out slowly
                vx = min(vx, 0.0) * self.reverse_scale
                wz = 0.0
            elif t > self.warn:
                f = (t - self.warn) / (self.stop - self.warn)
                s = 1.0 - (1.0 - self.min_scale) * min(1.0, f)
                vx *= s
                wz *= s
            out.twist.linear.x = vx
            out.twist.angular.z = wz
        self.pub.publish(out)


def main():
    rclpy.init()
    rclpy.spin(TipGuard())
    rclpy.shutdown()

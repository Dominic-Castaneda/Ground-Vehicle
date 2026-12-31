"""Low-level drive, the part a microcontroller does on a real car of this kind.

cmd_vel in, motor torque out; wheel encoders and gyro in, odometry out.
In 'coast' the motors are switched off so a person can push the vehicle by hand.
"""
import math

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float64, String
from tf2_ros import TransformBroadcaster

from .geometry import wrap

WHEELS = ['front_left', 'front_right', 'rear_left', 'rear_right']


class BaseDriver(Node):
    def __init__(self):
        super().__init__('base_driver')
        for k, v in dict(wheel_radius=0.0325, track_width=0.16, turn_slip=1.55, ticks_per_turn=960, max_speed=0.2, max_turn=1.6,
                         stall_torque=0.078, free_speed=21.0, command_timeout=0.5).items():
            setattr(self, k, self.declare_parameter(k, v).value)
        self.cmd, self.cmd_time, self.v = (0.0, 0.0), None, 0.0
        self.coast = False
        self.angle, self.rate, self.t_joint = None, dict.fromkeys(WHEELS, 0.0), None
        self.push = dict.fromkeys(WHEELS, 0.0)
        self.gyro, self.gyro_zero, self.still, self.turn_fix = 0.0, 0.0, 0, 0.0
        self.x = self.y = self.yaw = self.speed = 0.0
        self.t_imu = None
        self.motor = {w: self.create_publisher(Float64, f'motor/{w}', 10) for w in WHEELS}
        self.odom = self.create_publisher(Odometry, 'odom', 20)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd, 10)
        self.create_subscription(String, 'drive_mode', self.on_mode, 10)
        self.create_subscription(Imu, 'imu', self.on_imu, 50)
        self.create_subscription(JointState, 'joint_states', self.on_joints, 50)

    def on_mode(self, m):
        self.coast = m.data == 'coast'
        self.push = dict.fromkeys(WHEELS, 0.0)

    def on_cmd(self, m):
        v = max(-self.max_speed, min(self.max_speed, m.linear.x))
        w = max(-self.max_turn, min(self.max_turn, m.angular.z))
        self.cmd, self.cmd_time = (v, w), self.get_clock().now().nanoseconds * 1e-9

    def on_imu(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        z = m.angular_velocity.z
        # wheels not turning: learn the gyro's zero offset
        self.still = self.still + 1 if all(abs(r) < 0.02 for r in self.rate.values()) and self.cmd == (0.0, 0.0) else 0
        if self.still > 30:
            self.gyro_zero += 0.02 * (z - self.gyro_zero)
        self.gyro = z - self.gyro_zero
        if self.t_imu is not None and 0 < t - self.t_imu < 0.2 and self.still <= 30:
            self.yaw = wrap(self.yaw + self.gyro * (t - self.t_imu))
        self.t_imu = t

    def on_joints(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        tick = 2 * math.pi / self.ticks_per_turn
        now = {n[:-len('_wheel_joint')]: math.floor(p / tick) * tick for n, p in zip(m.name, m.position)}
        if self.angle is None or self.t_joint is None or t <= self.t_joint:
            self.angle, self.t_joint = now, t
            return
        dt = t - self.t_joint
        turned = {w: now[w] - self.angle[w] for w in WHEELS}
        self.angle, self.t_joint = now, t
        for w in WHEELS:
            self.rate[w] += 0.35 * (turned[w] / dt - self.rate[w])
        ds = sum(turned.values()) / 4 * self.wheel_radius
        self.x += ds * math.cos(self.yaw)
        self.y += ds * math.sin(self.yaw)
        self.speed = sum(self.rate.values()) / 4 * self.wheel_radius
        self.drive(t, min(dt, 0.05))
        self.publish(m.header.stamp)

    def drive(self, t, dt):
        v, w = self.cmd
        if self.cmd_time is None or t - self.cmd_time > self.command_timeout:
            v = w = 0.0
            self.cmd = (0.0, 0.0)
        # gentle start, firm stop
        self.v += max(-0.8 * dt, min(0.4 * dt, v - self.v)) if v >= 0 else max(-0.4 * dt, min(0.8 * dt, v - self.v))
        moving = abs(w) > 1e-3 or abs(self.v) > 1e-3
        self.turn_fix = max(-1.5, min(1.5, self.turn_fix + 1.5 * (w - self.gyro) * dt)) if moving else 0.0
        spin = (w + self.turn_fix) * self.turn_slip * self.track_width / 2
        k = self.stall_torque / self.free_speed
        for name in WHEELS:
            if self.coast:
                torque = 0.0
            else:
                goal = (self.v + (spin if 'right' in name else -spin)) / self.wheel_radius
                err = goal - self.rate[name]
                self.push[name] = max(-1.0, min(1.0, self.push[name] + 1.2 * err * dt)) if moving else self.push[name] * 0.9
                duty = max(-1.0, min(1.0, goal / self.free_speed + 0.10 * err + self.push[name]))
                torque = self.stall_torque * duty - k * self.rate[name]        # a DC motor: less torque the faster it spins
            self.motor[name].publish(Float64(data=torque))

    def publish(self, stamp):
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = stamp, 'odom', 'base_footprint'
        o.pose.pose.position.x, o.pose.pose.position.y = self.x, self.y
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(self.yaw / 2), math.cos(self.yaw / 2)
        o.twist.twist.linear.x, o.twist.twist.angular.z = self.speed, self.gyro
        self.odom.publish(o)
        tf = TransformStamped(header=o.header, child_frame_id='base_footprint')
        tf.transform.translation.x, tf.transform.translation.y = self.x, self.y
        tf.transform.rotation = o.pose.pose.orientation
        self.tf.sendTransform(tf)


def main():
    rclpy.init()
    try:
        rclpy.spin(BaseDriver())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass

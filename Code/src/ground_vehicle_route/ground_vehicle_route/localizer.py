"""Where is the vehicle? Draws a map while it is being taught, then finds itself on that map.

/mode 'teach'  start a fresh map, its zero is where the vehicle stands now
/mode 'hold'   teaching is over: freeze the map and save it
/mode 'repeat' load the map, search around the start of the route, then track
"""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster

from .geometry import compose, inverse, wrap, yaw_of
from .grid_map import GridMap

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
LIDAR_X = 0.038            # the lidar sits this far ahead of the vehicle's middle


def scan_points(m):
    """Lidar hits and the ends of beams that hit nothing, both seen from the vehicle's middle."""
    r = np.asarray(m.ranges, float)
    a = m.angle_min + np.arange(len(r)) * m.angle_increment
    hit = np.isfinite(r) & (r > m.range_min) & (r < m.range_max)
    none = np.isposinf(r) | (r >= m.range_max)
    d = np.stack([np.cos(a), np.sin(a)], 1)
    return d[hit] * r[hit, None] + [LIDAR_X, 0], d[none] * m.range_max + [LIDAR_X, 0]


class Localizer(Node):
    def __init__(self):
        super().__init__('localizer')
        self.cell = self.declare_parameter('cell', 0.03).value
        self.size = self.declare_parameter('map_size', 24.0).value
        self.lost_below = self.declare_parameter('lost_below', 0.35).value
        self.file = self.declare_parameter('map_file', 'route_map.npz').value
        self.mode, self.map, self.odoms, self.shift = 'idle', None, [], np.zeros(3)
        self.key, self.bad = None, 0
        self.tf = TransformBroadcaster(self)
        self.pub_shift = self.create_publisher(TransformStamped, 'map_to_odom', 10)
        self.pub_map = self.create_publisher(OccupancyGrid, 'map', LATCHED)
        self.pub_status = self.create_publisher(String, 'localizer_status', 10)
        self.create_subscription(Odometry, 'odom', self.on_odom, 100)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(String, 'mode', self.on_mode, LATCHED)

    def on_mode(self, m):
        if m.data == 'teach':
            self.map, self.key, self.start_here = GridMap(self.size, self.cell), None, True
        elif m.data == 'hold' and self.map is not None:
            self.map.refresh()
            np.savez_compressed(self.file, odds=self.map.odds, seen=self.map.seen, cell=self.cell, size=self.size)
            self.publish_map()
        elif m.data == 'repeat':
            d = np.load(self.file)
            self.map = GridMap(float(d['size']), float(d['cell']))
            self.map.odds, self.map.seen = d['odds'], d['seen']
            self.map.refresh()
            self.publish_map()
            self.searching, self.bad = True, 0
        self.mode = m.data

    def on_odom(self, m):
        p, t = m.pose.pose, m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.odoms.append((t, p.position.x, p.position.y, yaw_of(p.orientation)))
        del self.odoms[:-150]

    def odom_at(self, t):
        if not self.odoms:
            return None
        ts = [o[0] for o in self.odoms]
        k = int(np.searchsorted(ts, t))
        if k == 0 or k == len(ts):
            return np.array(self.odoms[min(k, len(ts) - 1)][1:])
        a, b = np.array(self.odoms[k - 1]), np.array(self.odoms[k])
        f = (t - a[0]) / max(b[0] - a[0], 1e-9)
        return np.array([a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2]), wrap(a[3] + f * wrap(b[3] - a[3]))])

    def on_scan(self, m):
        odom = self.odom_at(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
        if odom is None or self.mode == 'idle':
            return
        hits, misses = scan_points(m)
        status = self.mode
        if self.mode == 'teach':
            if self.start_here:
                self.shift, self.start_here = inverse(odom), False
            pose = compose(self.shift, odom)
            if self.key is not None:
                found, share = self.map.match(pose, hits, wide=False)
                if share > 0.5 and np.hypot(*(found - pose)[:2]) < 0.10 and abs(wrap(found[2] - pose[2])) < 0.12:
                    pose = found
                    self.shift = compose(pose, inverse(odom))
                status = f'mapping {share:.2f}'
            moved = self.key is None or np.hypot(*(pose - self.key)[:2]) > 0.12 or abs(wrap(pose[2] - self.key[2])) > 0.12
            if moved or self.map.seen.sum() == 0:
                for _ in range(2 if self.key is None else 1):
                    self.map.add_scan(pose, hits, misses)
                self.map.refresh()
                self.key = pose
                self.publish_map(m.header.stamp)
        elif self.mode in ('repeat', 'hold') and self.map is not None:
            if self.mode == 'repeat' and self.searching:
                pose = np.array(self.map.search((0.0, 0.0, 0.0), hits))
                pose, share = self.map.match(pose, hits)
                if share > 0.55:
                    self.shift, self.searching = compose(pose, inverse(odom)), False
                status = f'searching {share:.2f}'
            else:
                pose = compose(self.shift, odom)
                found, share = self.map.match(pose, hits, wide=False)
                d = found - pose
                good = share > self.lost_below and np.hypot(d[0], d[1]) < 0.15 and abs(wrap(d[2])) < 0.2
                self.bad = 0 if good else self.bad + 1
                if good:
                    d[2] = wrap(d[2])
                    self.shift = compose(pose + 0.5 * d, inverse(odom))
                status = f'lost {share:.2f}' if self.bad > 15 else f'tracking {share:.2f}'
        self.pub_status.publish(String(data=status))
        tf = TransformStamped(child_frame_id='odom')
        tf.header.stamp, tf.header.frame_id = m.header.stamp, 'map'
        tf.transform.translation.x, tf.transform.translation.y = float(self.shift[0]), float(self.shift[1])
        tf.transform.rotation.z, tf.transform.rotation.w = math.sin(self.shift[2] / 2), math.cos(self.shift[2] / 2)
        self.tf.sendTransform(tf)
        self.pub_shift.publish(tf)

    def publish_map(self, stamp=None):
        ys, xs = np.nonzero(self.map.seen)
        if not len(ys):
            return
        y0, y1, x0, x1 = ys.min(), ys.max() + 1, xs.min(), xs.max() + 1
        g = np.where(self.map.occupied, 100, np.where(self.map.seen & (self.map.odds < 0), 0, -1))[y0:y1, x0:x1]
        o = OccupancyGrid()
        o.header.frame_id, o.header.stamp = 'map', stamp or self.get_clock().now().to_msg()
        o.info.resolution, o.info.height, o.info.width = float(self.map.cell), g.shape[0], g.shape[1]
        o.info.origin.position.x = float(self.map.origin + x0 * self.map.cell)
        o.info.origin.position.y = float(self.map.origin + y0 * self.map.cell)
        o.info.origin.orientation.w = 1.0
        o.data = g.astype(np.int8).ravel().tolist()
        self.pub_map.publish(o)


def main():
    rclpy.init()
    try:
        rclpy.spin(Localizer())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass

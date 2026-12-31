"""Records the taught route, then drives it again and deals with whatever stands in the way.

Services: start_teaching, mark_destination, start_repeat, stop
States:   IDLE  TEACHING  TAUGHT  LOCATING  REPEATING  WAITING  DETOUR  BLOCKED  ARRIVED  MANUAL  LOST
"""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PoseStamped, Twist
from nav_msgs.msg import Odometry, Path as PathMsg
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import ColorRGBA, String
from std_srvs.srv import Trigger
from geometry_msgs.msg import TransformStamped
from visualization_msgs.msg import Marker, MarkerArray

from . import detour, route
from .geometry import compose, inverse, transform, wrap, yaw_of
from .grid_map import GridMap
from .localizer import LATCHED, scan_points

FRONT, SIDE = 0.135, 0.093          # the vehicle's middle to its bumper / outside of its wheels
CLEAR = 0.05                        # extra room kept on both sides when looking ahead


class RouteNode(Node):
    def __init__(self):
        super().__init__('route_node')
        p = lambda k, v: self.declare_parameter(k, v).value
        self.speed, self.slow_at, self.stop_at = p('speed', 0.2), p('slow_at', 0.9), p('stop_at', 0.4)
        self.patience, self.lookahead, self.goal_tol = p('wait_before_detour', 3.0), p('lookahead', 0.24), p('goal_tolerance', 0.02)
        self.route_file, self.map_file = p('route_file', 'route.yaml'), p('map_file', 'route_map.npz')
        self.state, self.odom, self.shift, self.status = 'IDLE', None, None, ''
        self.points, self.route, self.path, self.join = [], None, None, 0.0
        self.s = self.sp = 0.0
        self.live = self.known = None
        self.free = 9.0
        self.block_seen, self.block_end, self.wait_from, self.next_plan = [], 0.0, 0.0, 0.0
        self.front_gap = self.rear_gap = 9.0
        self.manual_until = 0.0
        self.pub_cmd = self.create_publisher(Twist, 'cmd_vel', 10)
        self.pub_drive = self.create_publisher(String, 'drive_mode', 10)
        self.pub_mode = self.create_publisher(String, 'mode', LATCHED)
        self.pub_state = self.create_publisher(String, 'route_state', LATCHED)
        self.pub_route = self.create_publisher(PathMsg, 'taught_route', LATCHED)
        self.pub_detour = self.create_publisher(PathMsg, 'detour', LATCHED)
        self.pub_pose = self.create_publisher(PoseStamped, 'vehicle_pose', 10)
        self.pub_marks = self.create_publisher(MarkerArray, 'route_markers', LATCHED)
        self.create_subscription(Odometry, 'odom', self.on_odom, 20)
        self.create_subscription(TransformStamped, 'map_to_odom', self.on_shift, 10)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(String, 'localizer_status', lambda m: setattr(self, 'status', m.data), 10)
        self.create_subscription(Twist, 'cmd_vel_manual', self.on_manual, 10)
        for name in ('start_teaching', 'mark_destination', 'start_repeat', 'stop'):
            self.create_service(Trigger, name, getattr(self, name))
        self.create_timer(0.05, self.tick)
        self.set_state('IDLE')

    # ------------------------------------------------------------ small helpers
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def set_state(self, s):
        if s != self.state or s == 'IDLE':
            self.get_logger().info(f'{self.state} -> {s}  (at {self.s:.2f} m)')
        self.state = s
        self.pub_state.publish(String(data=s))

    def pose(self):
        return None if self.odom is None or self.shift is None else compose(self.shift, self.odom)

    def send(self, v=0.0, w=0.0):
        m = Twist()
        m.linear.x, m.angular.z = float(v), float(w)
        self.pub_cmd.publish(m)

    def on_odom(self, m):
        p = m.pose.pose
        self.odom = np.array([p.position.x, p.position.y, yaw_of(p.orientation)])

    def on_shift(self, m):
        t = m.transform
        self.shift = np.array([t.translation.x, t.translation.y, yaw_of(t.rotation)])

    def on_manual(self, m):
        """A person takes over: automatic driving ends and needs a fresh start."""
        if self.state != 'MANUAL':
            self.pub_drive.publish(String(data='drive'))
            self.set_state('MANUAL')
        self.pub_cmd.publish(m)

    # ------------------------------------------------------------ services
    def start_teaching(self, _, res):
        self.send()
        self.points, self.shift = [], None
        self.pub_drive.publish(String(data='coast'))
        self.pub_mode.publish(String(data='teach'))
        self.set_state('TEACHING')
        res.success, res.message = True, 'Motors are off. Push the vehicle along the route.'
        return res

    def mark_destination(self, _, res):
        p = self.pose()
        if self.state != 'TEACHING' or p is None or len(self.points) < 5:
            res.success, res.message = False, 'Nothing has been taught yet.'
            return res
        self.points.append(p.copy())
        xy = route.clean(np.array(self.points)[:, :2])
        route.save(self.route_file, xy, self.points[0], p)
        self.pub_drive.publish(String(data='drive'))
        self.pub_mode.publish(String(data='hold'))
        self.show(self.pub_route, xy)
        self.set_state('TAUGHT')
        res.success, res.message = True, f'Route saved: {route.Path(xy).length:.2f} m.'
        return res

    def start_repeat(self, _, res):
        try:
            xy, start, self.goal = route.load(self.route_file)
        except OSError:
            res.success, res.message = False, 'No taught route found.'
            return res
        self.route = self.path = route.Path(xy)
        self.s = self.sp = self.join = 0.0
        self.live = GridMap(24.0, 0.05, hit=1.0, miss=0.5, top=3.0, bottom=-0.5)
        self.known = None
        self.shift = None
        self.pub_drive.publish(String(data='drive'))
        self.pub_mode.publish(String(data='repeat'))
        self.show(self.pub_route, xy)
        self.show(self.pub_detour, [])
        self.set_state('LOCATING')
        res.success, res.message = True, f'Repeating a {self.route.length:.2f} m route.'
        return res

    def stop(self, _, res):
        self.send()
        self.pub_drive.publish(String(data='drive'))
        self.set_state('IDLE')
        res.success, res.message = True, 'Stopped.'
        return res

    # ------------------------------------------------------------ lidar
    def on_scan(self, m):
        hits, misses = scan_points(m)
        ahead = hits[(np.abs(hits[:, 1]) < SIDE + 0.03)]
        self.front_gap = float(ahead[ahead[:, 0] > 0][:, 0].min(initial=9.0) - FRONT)
        self.rear_gap = float(-ahead[ahead[:, 0] < 0][:, 0].max(initial=-9.0) - FRONT)
        p = self.pose()
        if p is None or self.live is None or self.state not in ('REPEATING', 'WAITING', 'DETOUR', 'BLOCKED') or 'tracking' not in self.status:
            return
        if self.known is None:
            d = np.load(self.map_file)
            self.known = GridMap(float(d['size']), float(d['cell']))
            self.known.odds = d['odds']
            self.known.refresh()
        self.live.add_scan(p, hits, misses, reach=4.0)
        self.look_ahead(p)
        self.draw(p)

    def new_points(self):
        """Middles of the cells where something stands now that was not there when the route was taught."""
        r, c = np.nonzero(self.live.occupied)
        pts = np.stack([c, r], 1) * self.live.cell + self.live.origin + self.live.cell / 2
        if not len(pts):
            return pts
        ij = self.known.index(pts)
        return pts[self.known.distance[ij[:, 1], ij[:, 0]] > 0.15]

    def look_ahead(self, p):
        """How far the vehicle can follow its path before its body would touch something new."""
        new = self.new_points()
        self.new = new
        s = np.arange(self.sp, min(self.path.length, self.sp + 1.6) + 0.01, 0.04)
        self.free, hit = 9.0, None
        if len(new) and len(s):
            near = new[np.hypot(*(new - p[:2]).T) < 2.2]
            if len(near):
                line = self.path.at(s)
                d = np.hypot(line[:, None, 0] - near[None, :, 0], line[:, None, 1] - near[None, :, 1])
                touch = d < SIDE + CLEAR + 0.02
                # what is beside or behind the vehicle is no reason to stop
                front = transform(inverse(p), near)[:, 0] > 0.0
                touch &= front[None]
                rows = touch.any(1)
                if rows.any():
                    k = int(rows.argmax())
                    self.free = max(0.0, float(s[k] - self.sp) + float(np.min(d[k][touch[k]])) - FRONT)
                    hit = near[touch.any(0)].mean(0)
        self.block_seen.append((self.now(), hit))
        del self.block_seen[:-20]

    def moving_away(self):
        """Has the thing in the way moved in the last second and a half?"""
        t = self.now()
        seen = [h for a, h in self.block_seen if h is not None and t - a < 1.5]
        return len(seen) > 3 and np.hypot(*(np.mean(seen[-3:], 0) - np.mean(seen[:3], 0))) > 0.12

    # ------------------------------------------------------------ driving
    def tick(self):
        p = self.pose()
        if p is not None:
            m = PoseStamped()
            m.header.frame_id, m.header.stamp = 'map', self.get_clock().now().to_msg()
            m.pose.position.x, m.pose.position.y = float(p[0]), float(p[1])
            m.pose.orientation.z, m.pose.orientation.w = math.sin(p[2] / 2), math.cos(p[2] / 2)
            self.pub_pose.publish(m)
        if self.state == 'TEACHING':
            if p is not None and 'mapping' in self.status and (not self.points or np.hypot(*(p - self.points[-1])[:2]) > 0.04):
                self.points.append(p.copy())
                self.show(self.pub_route, np.array(self.points)[:, :2])
        elif self.state == 'LOCATING':
            self.send()
            if p is not None and 'tracking' in self.status:
                self.set_state('REPEATING')
        elif self.state in ('REPEATING', 'WAITING', 'DETOUR', 'BLOCKED', 'LOST'):
            if p is None or 'lost' in self.status:
                self.send()
                if self.state != 'LOST':
                    self.set_state('LOST')
                return
            if self.state == 'LOST':
                self.set_state('REPEATING')
            if self.known is None:
                self.send()
                return
            self.follow(p)

    def follow(self, p):
        t = self.now()
        self.sp, off = self.path.progress(p, self.sp - 0.1, self.sp + 0.4)
        on_detour = self.path is not self.route
        if not on_detour:
            self.s = self.sp
        elif self.sp > self.path.length - 0.12:                 # back on the taught route
            self.path, self.s = self.route, self.route.progress(p, self.join - 0.5, self.join + 0.5)[0]
            self.sp, on_detour = self.s, False
            self.show(self.pub_detour, [])
            self.set_state('REPEATING')

        left = self.route.length - self.s if not on_detour else 9.0
        close = min(self.free, self.front_gap - 0.04 if self.front_gap < 0.12 else 9.0)
        stop_at = 0.16 if on_detour else self.stop_at
        blocked = close < min(stop_at, max(0.04, left - 0.02) if left < 0.5 else 9.0)
        if self.state in ('REPEATING', 'DETOUR') and blocked:
            self.wait_from = t
            self.set_state('WAITING')
        if self.state in ('WAITING', 'BLOCKED'):
            self.send()
            if not blocked and close > stop_at + 0.05:
                self.set_state('DETOUR' if on_detour else 'REPEATING')
            elif t - self.wait_from > (0.6 if on_detour else self.patience) and not self.moving_away() and t > self.next_plan:
                self.next_plan = t + 1.5
                self.find_detour(p, on_detour)
            return
        if on_detour and t > self.next_plan and self.free < 0.8:   # it sees more of the obstacle now: adjust the way around
            self.next_plan = t + 1.0
            self.find_detour(p, True)

        if left < 0.20 and not on_detour:
            return self.finish(p)
        aim = transform(inverse(p), self.path.at(self.sp + self.lookahead)[None])[0]
        a = math.atan2(aim[1], aim[0])
        if abs(a) > 0.9:                                         # pointing the wrong way: turn on the spot first
            return self.send(0.0, math.copysign(min(1.2, 2.0 * abs(a)), a))
        v = self.speed * (0.7 if on_detour else 1.0)
        v = min(v, self.speed * max(0.35, 1 - abs(a)))
        if self.free < self.slow_at:
            v = min(v, max(0.06, self.speed * (self.free - stop_at * 0.6) / (self.slow_at - stop_at * 0.6)))
        v = min(v, max(0.05, 0.6 * left))
        self.send(v, 2 * v * math.sin(a) / max(0.12, np.hypot(*aim)))

    def finish(self, p):
        """Last few centimetres: stop on the spot, then turn to the heading it was left at."""
        to = transform(inverse(p), self.goal[None, :2])[0]
        turn = wrap(self.goal[2] - p[2])
        if to[0] > self.goal_tol and self.front_gap > 0.05:
            return self.send(max(0.04, min(self.speed, 0.7 * to[0])), max(-0.8, min(0.8, 4.0 * to[1])))
        if abs(turn) > 0.035:
            return self.send(0.0, math.copysign(max(0.25, min(1.0, 1.5 * abs(turn))), turn))
        self.send()
        self.set_state('ARRIVED')

    def find_detour(self, p, on_detour):
        if self.front_gap < 0.10 and self.rear_gap > 0.25:       # too close to turn: back off a little first
            self.send(-0.08)
            self.next_plan = 0.0
            return
        live = self.live

        def solid(pts):
            ij = live.index(pts)
            now = live.odds[ij[:, 1], ij[:, 0]] > 0.8
            ij = self.known.index(pts)
            taught = self.known.distance[ij[:, 1], ij[:, 0]] < 0.03
            ij = live.index(pts)
            return now | (taught & ~(live.seen & (live.odds < -0.4))[ij[:, 1], ij[:, 0]])

        first = self.s
        if len(self.new):                                        # join the route behind the obstacle, not in front of it
            s = np.arange(self.s, min(self.route.length, self.s + 2.5), 0.05)
            line = self.route.at(s)
            d = np.hypot(line[:, None, 0] - self.new[None, :, 0], line[:, None, 1] - self.new[None, :, 1]).min(1)
            hit = np.nonzero(d < SIDE + CLEAR + 0.04)[0]
            if len(hit):
                first = float(s[hit[-1]]) + 0.15 if hit[-1] < len(s) - 1 else self.route.length + 1
        found = detour.plan(p, self.route, first, solid) if first <= self.route.length else None
        if found is None:
            if not on_detour or self.state != 'DETOUR':
                if self.state != 'BLOCKED':
                    self.set_state('BLOCKED')
            return
        self.path, self.join = found
        self.sp, self.free = 0.0, 9.0
        self.look_ahead(p)
        self.show(self.pub_detour, self.path.xy)
        if self.state != 'DETOUR':
            self.set_state('DETOUR')

    # ------------------------------------------------------------ pictures for RViz
    def show(self, pub, xy):
        m = PathMsg()
        m.header.frame_id, m.header.stamp = 'map', self.get_clock().now().to_msg()
        for x, y in xy:
            q = PoseStamped(header=m.header)
            q.pose.position.x, q.pose.position.y, q.pose.orientation.w = float(x), float(y), 1.0
            m.poses.append(q)
        pub.publish(m)

    def draw(self, p):
        def mark(i, kind, scale, rgba, pts):
            k = Marker(id=i, type=kind, action=Marker.ADD if len(pts) else Marker.DELETE, ns='route')
            k.header.frame_id = 'map'
            k.scale.x, k.scale.y, k.scale.z = scale
            k.color = ColorRGBA(r=rgba[0], g=rgba[1], b=rgba[2], a=rgba[3])
            k.pose.orientation.w = 1.0
            k.points = [Point(x=float(a), y=float(b), z=0.04) for a, b in pts]
            return k
        ahead = self.path.at(np.arange(self.sp, min(self.path.length, self.sp + min(0.9, max(0.1, self.free)))+0.02, 0.05))
        color = (0.9, 0.1, 0.1, 0.45) if self.state in ('WAITING', 'BLOCKED') else (0.1, 0.7, 0.3, 0.35)
        self.pub_marks.publish(MarkerArray(markers=[
            mark(0, Marker.POINTS, (0.05, 0.05, 0.05), (0.90, 0.15, 0.10, 1.0), self.new),
            mark(1, Marker.LINE_STRIP, (2 * SIDE, 0.0, 0.0), color, ahead if len(ahead) > 1 else [])]))


def main():
    rclpy.init()
    try:
        rclpy.spin(RouteNode())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass

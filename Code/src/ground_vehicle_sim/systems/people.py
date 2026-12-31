"""The people in the simulation, as a Gazebo system.

Hand: pushes the vehicle at its rear bar along one of the routes in lab.json (only while teaching).
Walker: a person who walks from A to B through the room.
Both take text commands on the Gazebo topic /people:  "push ROUTE", "release", "walk x0 y0 x1 y1 speed", "home"
"""
import json
import math
import os

from gz.math7 import Pose3d, Vector3d
from gz.msgs10.clock_pb2 import Clock
from gz.msgs10.stringmsg_pb2 import StringMsg
from gz.sim8 import Link, Model, World, world_entity
from gz.transport13 import Node

LAB = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'worlds', 'lab.json')


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def spline(p, step=0.02):
    out = []
    q = [p[0]] + p + [p[-1]]
    for i in range(1, len(q) - 2):
        a, b, c, d = q[i - 1], q[i], q[i + 1], q[i + 2]
        n = max(2, int(math.hypot(c[0] - b[0], c[1] - b[1]) / step))
        for k in range(n):
            t = k / n
            out.append([0.5 * (2 * b[j] + (c[j] - a[j]) * t + (2 * a[j] - 5 * b[j] + 4 * c[j] - d[j]) * t * t
                               + (3 * b[j] - a[j] - 3 * c[j] + d[j]) * t ** 3) for j in (0, 1)])
    return out + [p[-1]]


class People:
    def configure(self, entity, sdf, ecm, event_mgr):
        self.world = World(entity)
        self.lines = {k: spline(v) for k, v in json.load(open(LAB))['routes'].items()}
        self.line = self.lines['storeroom']
        self.todo, self.mode, self.k, self.turn = [], None, 0, 0.0
        self.walk, self.t0, self.vehicle, self.person = None, 0.0, None, None
        self.node = Node()
        self.done = self.node.advertise('/people/status', StringMsg)
        # Gazebo's own /clock ticks 1000 times a second, too many for the Python nodes; this one ticks 100 times
        self.clock = self.node.advertise('/clock_100hz', Clock)
        self.node.subscribe(StringMsg, '/people', lambda m: self.todo.append(m.data))

    def say(self, s):
        self.done.publish(StringMsg(data=s))

    def pre_update(self, info, ecm):
        ns = round(info.sim_time.total_seconds() * 1e9)
        if ns // 10_000_000 != (ns - 1_000_000) // 10_000_000 or info.paused:
            c = Clock()
            c.sim.sec, c.sim.nsec = ns // 1_000_000_000, ns % 1_000_000_000
            self.clock.publish(c)
        if info.paused:
            return
        t = info.sim_time.total_seconds()
        while self.todo:
            w = self.todo.pop(0).split()
            if w[0] == 'push':
                self.line = self.lines[w[1] if len(w) > 1 else 'storeroom']
                self.mode, self.k, self.turn = 'push', 0, 0.0
            elif w[0] == 'release':
                self.mode = None
            elif w[0] == 'walk':
                self.walk, self.t0 = [float(v) for v in w[1:6]], t
                self.person = Model(self.world.model_by_name(ecm, 'person'))
            elif w[0] == 'home' and self.person:
                self.walk = None
                self.person.set_world_pose_cmd(ecm, Pose3d(-45, -30, 0, 0, 0, 0))
        if self.walk:
            x0, y0, x1, y1, v = self.walk
            L = math.hypot(x1 - x0, y1 - y0)
            f = min(1.0, (t - self.t0) * v / L)
            self.person.set_world_pose_cmd(ecm, Pose3d(x0 + f * (x1 - x0), y0 + f * (y1 - y0), 0, 0, 0, math.atan2(y1 - y0, x1 - x0)))
            if f >= 1:
                self.walk = None
        if self.mode == 'push':
            self.push(ecm, info.dt.total_seconds())

    def push(self, ecm, dt):
        if self.vehicle is None:
            m = Model(self.world.model_by_name(ecm, 'ground_vehicle'))
            self.vehicle = Link(m.link_by_name(ecm, 'base_footprint'))
            self.vehicle.enable_velocity_checks(ecm, True)
            return
        pose, vel, spin = self.vehicle.world_pose(ecm), self.vehicle.world_linear_velocity(ecm), self.vehicle.world_angular_velocity(ecm)
        if vel is None or spin is None:
            return
        x, y, yaw = pose.x(), pose.y(), pose.yaw()
        n = len(self.line)
        while self.k < n - 1 and math.hypot(self.line[self.k + 1][0] - x, self.line[self.k + 1][1] - y) < math.hypot(self.line[self.k][0] - x, self.line[self.k][1] - y):
            self.k += 1
        left = (n - 1 - self.k) * 0.02
        ahead = self.line[min(n - 1, self.k + 14)]
        end = math.atan2(self.line[-1][1] - self.line[-8][1], self.line[-1][0] - self.line[-8][0])
        err = wrap((math.atan2(ahead[1] - y, ahead[0] - x) if left > 0.15 else end) - yaw)
        want = min(0.25, 0.05 + 0.6 * left) if left > 0.02 else 0.0
        want *= max(0.3, math.cos(err))
        fwd = vel.x() * math.cos(yaw) + vel.y() * math.sin(yaw)
        self.f = getattr(self, 'f', 0.0) + 12.0 * (want - fwd) * dt
        self.f = max(-3.0, min(6.0, self.f))
        w = max(-1.2, min(1.2, 2.5 * err))
        self.turn = max(-1.2, min(1.2, self.turn + 6.0 * (w - spin.z()) * dt))
        force = max(-6.0, min(8.0, self.f + 14.0 * (want - fwd)))
        self.vehicle.add_world_wrench(ecm, Vector3d(force * math.cos(yaw), force * math.sin(yaw), 0),
                                      Vector3d(0, 0, max(-1.5, min(1.5, self.turn + 0.25 * (w - spin.z())))))
        if left <= 0.02 and abs(fwd) < 0.01:
            self.mode, self.f = None, 0.0
            self.say('pushed')


def get_system():
    return People()

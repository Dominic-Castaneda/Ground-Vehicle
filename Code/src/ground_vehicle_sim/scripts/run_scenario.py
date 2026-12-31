#!/usr/bin/env python3
"""Plays the person in the lab: teaches the route, puts the vehicle back at the start, gets in its way, and scores each run
with the simulator's true position (which the vehicle itself never sees).

    ros2 run ground_vehicle_sim run_scenario.py teach,clear,box /tmp/ground_vehicle

Without a name the destination is in the storeroom. Others: teach@drums,clear@drums  teach@robot_table,clear@robot_table
Every destination is taught by pushing the vehicle there once; each taught route is kept in the data folder under its name.
"""
import csv
import json
import math
import os
import shutil
import sys

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from ros_gz_interfaces.msg import Contacts, Entity
from ros_gz_interfaces.srv import SetEntityPose
from std_msgs.msg import String
from std_srvs.srv import Trigger

# place: how far off the vehicle is put back (x, y, degrees).  things: (name, x, y, degrees, metres driven when it appears)
# walk: (metres driven, from x, y, to x, y, speed).  clear_after: seconds the way stays shut before someone clears it
SCENARIOS = {
    'clear': dict(),
    'offset_left': dict(place=(-.05, .08, 8)),
    'offset_right': dict(place=(.06, -.08, -9)),
    'box': dict(place=(.02, .03, -3), things=[('box_a', 2.55, 4.60, 10, 0)]),
    'tote_storeroom': dict(place=(-.03, -.02, 4), things=[('tote', 6.98, 3.15, 80, 0)]),
    'two_boxes': dict(things=[('box_a', 2.35, 4.55, -15, 0), ('box_b', 6.95, 3.3, 20, 0)]),
    'person': dict(place=(.03, -.03, 5), walk=[(3.4, 4.6, 3.1, 1.2, 4.5, .45)]),
    'person_and_box': dict(walk=[(1.0, 2.6, 3.75, 2.6, 5.1, .5)], things=[('box_b', 4.05, 3.0, 0, 0)]),
    'sudden_box': dict(place=(0, .04, -4), things=[('box_a', None, .75, 5, 1.4)]),
    'door_shut': dict(things=[('barrier', 5.0, 1.6, 90, 0)], clear_after=15.0),
    'door_stays_shut': dict(things=[('barrier', 5.0, 1.6, 90, 0)], clear_after=None),
    # on the other routes
    'box_by_robot': dict(place=(.02, .03, -3), things=[('box_a', 1.95, 1.80, 10, 0)]),
    'box_by_shelves': dict(place=(-.03, .02, 4), things=[('box_b', 6.40, 1.66, 15, 0)]),
    # not scored: a bit of everything, for the video
    'showcase': dict(things=[('box_a', 2.55, 4.60, 10, 0), ('tote', 6.98, 3.15, 80, 0)], walk=[(3.4, 4.6, 3.1, 1.2, 4.5, .45)]),
}
FILES = ('route.yaml', 'route_map.npz', 'taught_truth.csv')
L, W = 0.13, 0.093


def outline():
    a, b = np.linspace(-L, L, 27), np.linspace(-W, W, 19)
    return np.vstack([np.c_[a, a * 0 + W], np.c_[a, a * 0 - W], np.c_[b * 0 + L, b], np.c_[b * 0 - L, b]])


def gap(pose, o):
    """Free space between the vehicle's outline and a footprint."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    p = outline() @ np.array([[c, s], [-s, c]]) + pose[:2] - [o['x'], o['y']]
    if o.get('kind') == 'round':
        return float((np.hypot(*p.T) - o['w'] / 2).min())
    c, s = math.cos(-o['yaw']), math.sin(-o['yaw'])
    p = np.abs(p @ np.array([[c, s], [-s, c]])) - [o['w'] / 2, o['d'] / 2]
    return float((np.hypot(*np.maximum(p, 0).T) + np.minimum(p.max(1), 0)).min())


class Runner(Node):
    def __init__(self, data):
        super().__init__('scenario', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.data, self.true, self.est, self.state, self.pushed, self.bumps = data, None, None, '', False, 0
        self.lab = json.load(open(get_package_share_directory('ground_vehicle_sim') + '/worlds/lab.json'))
        self.create_subscription(Odometry, 'ground_truth', self.on_true, 20)
        self.create_subscription(PoseStamped, 'vehicle_pose', self.on_est, 20)
        self.create_subscription(String, 'route_state', lambda m: setattr(self, 'state', m.data),
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(String, 'people/status', lambda m: setattr(self, 'pushed', True), 10)
        self.create_subscription(Contacts, 'bump', self.on_bump, 10)
        self.people = self.create_publisher(String, 'people', 10)
        self.set_pose = self.create_client(SetEntityPose, '/world/lab/set_pose')

    def on_true(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.true = (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def on_est(self, m):
        p, q = m.pose.position, m.pose.orientation
        self.est = (p.x, p.y, 2 * math.atan2(q.z, q.w))

    def on_bump(self, m):
        self.bumps += any('floor' not in c.collision1.name + c.collision2.name for c in m.contacts)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def wait(self, test, limit):
        end = self.now() + limit
        while not test() and (self.now() < end or self.now() == 0):
            rclpy.spin_once(self, timeout_sec=0.05)
        return test()

    def pause(self, s):
        self.wait(lambda: False, s)

    def call(self, name):
        c = self.create_client(Trigger, name)
        c.wait_for_service()
        f = c.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, f)
        self.get_logger().info(f'{name}: {f.result().message}')
        return f.result().success

    def put(self, name, x, y, yaw=0.0, z=0.0):
        r = SetEntityPose.Request()
        r.entity.name, r.entity.type = name, Entity.MODEL
        r.pose.position.x, r.pose.position.y, r.pose.position.z = float(x), float(y), float(z)
        r.pose.orientation.z, r.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.set_pose.wait_for_service()
        rclpy.spin_until_future_complete(self, self.set_pose.call_async(r))

    def ready(self):
        self.wait(lambda: self.now() > 0 and self.true is not None and self.count_subscribers('people') > 0, 1e9)
        self.pause(3.0)

    # ---------------------------------------------------------------- the destinations
    def go_to(self, route, load):
        """Put the green mark at the destination, and hand the vehicle the route it was taught for it."""
        self.put('goal_pad', *self.lab['routes'][route][-1])
        if load:
            for f in FILES:
                shutil.copy(f'{self.data}/{route}_{f}', f'{self.data}/{f}')

    # ---------------------------------------------------------------- teaching
    def teach(self, route='storeroom'):
        self.go_to(route, False)
        for f in FILES[:2]:
            if os.path.exists(f'{self.data}/{f}'):
                os.remove(f'{self.data}/{f}')
        self.put('ground_vehicle', *self.lab['start'][:2], self.lab['start'][2], 0.003)
        self.pause(1.5)
        self.call('start_teaching')
        self.pause(1.0)
        self.pushed, line, t0 = False, [self.true], self.now()
        self.people.publish(String(data='push ' + route))
        while not self.pushed and self.now() - t0 < 180:
            self.pause(0.05)
            line.append(self.true)
        self.people.publish(String(data='release'))
        self.pause(0.5)
        line.append(self.true)
        ok = self.pushed and self.call('mark_destination')
        np.savetxt(self.data + '/taught_truth.csv', line, delimiter=',', header='x,y,heading', fmt='%.4f')
        ok = ok and self.wait(lambda: os.path.exists(f'{self.data}/route_map.npz'), 10)
        self.pause(0.5)                                      # the vehicle is still writing its map
        for f in FILES if ok else ():
            shutil.copy(f'{self.data}/{f}', f'{self.data}/{route}_{f}')
        a = np.array(line)
        print(json.dumps(dict(scenario='teach', route=route, ok=ok, seconds=round(self.now() - t0, 1),
                              length_m=round(float(np.hypot(*np.diff(a[:, :2], axis=0).T).sum()), 2), end=[round(v, 3) for v in self.true])), flush=True)

    # ---------------------------------------------------------------- one scored run
    def run(self, name, route='storeroom'):
        sc = SCENARIOS[name]
        self.go_to(route, True)
        taught = np.loadtxt(self.data + '/taught_truth.csv', delimiter=',')
        cum = np.r_[0, np.cumsum(np.hypot(*np.diff(taught[:, :2], axis=0).T))]
        dx, dy, dyaw = sc.get('place', (0, 0, 0))
        for m in self.lab['movable']:
            self.put(m, -30 - 3 * list(self.lab['movable']).index(m), -30)
        self.put('ground_vehicle', taught[0, 0] + dx, taught[0, 1] + dy, taught[0, 2] + math.radians(dyaw), 0.003)
        solid, things, walks = [dict(o) for o in self.lab['prints']], list(sc.get('things', [])), list(sc.get('walk', []))
        self.pause(2.0)

        def place(n, x, y, deg):
            if x is None:                                    # straight in front of the vehicle, y metres ahead
                x, y = self.true[0] + y * math.cos(self.true[2]), self.true[1] + y * math.sin(self.true[2])
            self.put(n, x, y, math.radians(deg))
            w, d = self.lab['movable'][n]
            solid.append(dict(name=n, x=x, y=y, yaw=math.radians(deg), w=w, d=d, kind='new'))
        for t in [t for t in things if t[4] == 0]:
            place(*t[:4])
            things.remove(t)
        self.pause(0.5)
        self.bumps, self.state = 0, ''
        self.call('start_repeat')
        t0, s, rows, states, walk, walked, shut = self.now(), 0.0, [], [], None, 1e9, None
        while self.now() - t0 < 240:
            self.pause(0.05)
            t, p = self.now(), self.true
            near = (cum > s - 0.3) & (cum < s + 1.5)
            d = np.hypot(taught[:, 0] - p[0], taught[:, 1] - p[1])
            k = int(np.where(near, d, 99).argmin())
            s = max(s, float(cum[k]))
            for th in [x for x in things if s >= x[4]]:
                place(*th[:4])
                things.remove(th)
            for w in [w for w in walks if s >= w[0]]:
                walk = (t,) + w[1:]
                self.people.publish(String(data='walk ' + ' '.join(map(str, w[1:]))))
                walks.remove(w)
            if walk:
                f = min(1.0, (t - walk[0]) * walk[5] / math.hypot(walk[3] - walk[1], walk[4] - walk[2]))
                who = dict(x=walk[1] + f * (walk[3] - walk[1]), y=walk[2] + f * (walk[4] - walk[2]),
                           yaw=math.atan2(walk[4] - walk[2], walk[3] - walk[1]), w=.66, d=.28)
                walked = min(walked, gap(p, who))
            if self.state and (not states or states[-1][1] != self.state):
                states.append((round(t - t0, 1), self.state, round(s, 2)))
            g = min((gap(p, o), o['name']) for o in solid)
            rows.append((round(t - t0, 2), *[round(v, 4) for v in p], *[round(v, 4) for v in (self.est or (0, 0, 0))],
                         self.state, round(float(d[k]), 4), round(g[0], 4), g[1]))
            if self.state == 'BLOCKED':
                shut = shut or t
                if sc.get('clear_after') and t - shut > sc['clear_after']:
                    for o in [o for o in solid if o.get('kind') == 'new']:
                        self.put(o['name'], -60, -30)
                        solid.remove(o)
                    sc = dict(sc, clear_after=None)
                elif 'clear_after' in sc and sc['clear_after'] is None and t - shut > 30 and any(o.get('kind') == 'new' for o in solid):
                    break
            elif self.state != 'WAITING':
                shut = None
            if self.state == 'ARRIVED':
                self.pause(0.5)
                break
        self.call('stop')
        p, goal = self.true, taught[-1]
        turn = (p[2] - goal[2] + math.pi) % (2 * math.pi) - math.pi
        # off the line only counts where it was following the taught route, not while going around something
        on_line, last = [], -9
        for r in rows:
            last = r[0] if r[7] in ('DETOUR', 'WAITING', 'BLOCKED', 'LOCATING') else last
            if r[7] == 'REPEATING' and r[0] - last > 1.5:
                on_line.append(r[8])
        res = dict(scenario=name, route=route, started=round(t0, 2), arrived=self.state in ('ARRIVED',) or any(x[1] == 'ARRIVED' for x in states), seconds=round(rows[-1][0], 1),
                   goal_off_cm=round(100 * math.hypot(p[0] - goal[0], p[1] - goal[1]), 1), goal_turn_deg=round(math.degrees(turn), 1),
                   route_off_cm=dict(mean=round(100 * float(np.mean(on_line)), 1), max=round(100 * float(np.max(on_line)), 1)) if on_line else None,
                   smallest_gap_cm=round(100 * min(r[9] for r in rows), 1), smallest_gap_to=min(rows, key=lambda r: r[9])[10],
                   gap_to_new_cm=round(100 * min([r[9] for r in rows if r[10] in self.lab['movable']], default=float('nan')), 1),
                   gap_to_person_cm=None if walked > 1e8 else round(100 * walked, 1), touches=self.bumps, states=states)
        name += '' if route == 'storeroom' else '_' + route
        with open(f'{self.data}/{name}.csv', 'w', newline='') as f:
            csv.writer(f).writerows([['t', 'x', 'y', 'heading', 'est_x', 'est_y', 'est_heading', 'state', 'off_route', 'gap', 'nearest']] + rows)
        json.dump(res, open(f'{self.data}/{name}.json', 'w'), indent=1)
        print(json.dumps(res), flush=True)
        self.people.publish(String(data='home'))


def main():
    args = rclpy.utilities.remove_ros_args(sys.argv)[1:]
    rclpy.init()
    n = Runner(args[1] if len(args) > 1 else '/tmp/ground_vehicle')
    n.ready()
    todo = args[0].split(',') if args else ['teach', 'clear']
    for item in todo:
        name, _, route = item.partition('@')
        route = route or 'storeroom'
        if name == 'teach' or not os.path.exists(f'{n.data}/{route}_route.yaml'):
            n.teach(route)
        if name != 'teach':
            n.run(name, route)


if __name__ == '__main__':
    main()

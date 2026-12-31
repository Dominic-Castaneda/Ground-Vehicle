#!/usr/bin/env python3
"""Checks that a person can take over, and that the vehicle stops by itself when commands stop coming.
Needs a running lab with a taught route."""
import math

import rclpy
from geometry_msgs.msg import Twist

from run_scenario import Runner


def main():
    rclpy.init()
    n = Runner('/tmp/ground_vehicle')
    n.ready()
    manual, direct = n.create_publisher(Twist, 'cmd_vel_manual', 10), n.create_publisher(Twist, 'cmd_vel', 10)
    speed = lambda a, b, t: math.hypot(a[0] - b[0], a[1] - b[1]) / t
    n.call('start_repeat')
    assert n.wait(lambda: n.state == 'REPEATING', 10)
    n.pause(3)
    a = n.true; n.pause(1); print('driving itself, m/s', round(speed(n.true, a, 1), 2))
    m = Twist(); m.linear.x = 5.0
    for _ in range(20):                       # far too fast on purpose
        manual.publish(m); n.pause(0.1)
    a = n.true
    for _ in range(10):
        manual.publish(m); n.pause(0.1)
    print('person asks for 5 m/s, gets', round(speed(n.true, a, 1), 2), 'state', n.state)
    a = n.true; n.pause(1.5); b = n.true; n.pause(2)
    print('no more commands: rolled on', round(100 * speed(b, a, 1), 1), 'cm, then moved', round(100 * speed(n.true, b, 1), 1), 'cm in 2 s; state', n.state)


if __name__ == '__main__':
    main()

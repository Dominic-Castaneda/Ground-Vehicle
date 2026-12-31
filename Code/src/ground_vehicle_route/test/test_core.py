"""Checks of the parts that need no ROS or simulator:  python -m pytest"""
import math

import numpy as np

from ground_vehicle_route import detour, route
from ground_vehicle_route.geometry import compose, inverse, transform
from ground_vehicle_route.grid_map import GridMap


def room_scan(pose, n=360):
    """Lidar in an empty 6 x 4 m room with one 1 x 1 m pillar at (1, 1)."""
    walls = [((-3, -2), (3, -2)), ((3, -2), (3, 2)), ((3, 2), (-3, 2)), ((-3, 2), (-3, -2)),
             ((1, .5), (2, .5)), ((1, .5), (1, 1.5)), ((2, .5), (2, 1.5)), ((1, 1.5), (2, 1.5))]
    out = []
    for a in np.linspace(-math.pi, math.pi, n, endpoint=False):
        d, best = np.array([math.cos(pose[2] + a), math.sin(pose[2] + a)]), 99
        for p, q in walls:
            p, e = np.array(p, float), np.array(q, float) - np.array(p, float)
            den = d[0] * e[1] - d[1] * e[0]
            if abs(den) > 1e-9:
                w = p - pose[:2]
                t, u = (w[0] * e[1] - w[1] * e[0]) / den, (w[0] * d[1] - w[1] * d[0]) / den
                if t > 0 and 0 <= u <= 1:
                    best = min(best, t)
        out.append([best * math.cos(a), best * math.sin(a)])
    return np.array(out)


def test_compose_inverse():
    a = np.array([1.0, -2.0, 2.5])
    assert np.allclose(compose(a, inverse(a)), 0, atol=1e-9)


def test_match_recovers_small_offset():
    g, true = GridMap(12, 0.03), np.array([-1.0, -0.5, 0.3])
    for _ in range(3):
        g.add_scan(true, room_scan(true))
    g.refresh()
    found, share = g.match(true + [0.08, -0.06, 0.07], room_scan(true))
    assert np.hypot(*(found - true)[:2]) < 0.015 and abs(found[2] - true[2]) < 0.01 and share > 0.9


def test_search_after_rough_placement():
    g, true = GridMap(12, 0.03), np.array([-1.0, -0.5, 0.3])
    for _ in range(3):
        g.add_scan(np.zeros(3) + [-1.2, -0.6, 0], room_scan(np.array([-1.2, -0.6, 0])))
    g.refresh()
    found, _ = g.match(g.search((-1.3, -0.4, 0), room_scan(true)), room_scan(true))
    assert np.hypot(*(found - true)[:2]) < 0.03


def test_progress_stays_on_its_own_leg():
    p = route.Path([[0, 0], [2, 0], [2, 0.3], [0, 0.3]])
    assert p.progress((1.0, 0.1), 0.8, 1.4)[0] < 1.1


def test_detour_goes_around_and_rejoins():
    r = route.Path([[0, 0], [4, 0]])
    box = lambda q: (np.abs(q[:, 0] - 1.5) < 0.2) & (np.abs(q[:, 1]) < 0.2)
    path, join = detour.plan((0.8, 0, 0), r, 1.9, box)
    xy = path.at(np.arange(0, path.length, 0.02))
    gap = np.hypot(np.maximum(np.abs(xy[:, 0] - 1.5) - 0.2, 0), np.maximum(np.abs(xy[:, 1]) - 0.2, 0))
    assert gap.min() > 0.14 and join < 3.0 and abs(xy[-1, 1]) < 0.05


def test_no_way_around():
    r = route.Path([[0, 0], [4, 0]])
    assert detour.plan((0.8, 0, 0), r, 1.9, lambda q: np.abs(q[:, 0] - 1.5) < 0.1) is None


def test_route_file(tmp_path):
    xy = route.clean([[0, 0], [0.5, 0.1], [1, 0.1], [2, 0.5]])
    route.save(tmp_path / 'r.yaml', xy, [0, 0, 0], [2, 0.5, 0.4])
    a, _, goal = route.load(tmp_path / 'r.yaml')
    assert np.allclose(a, xy, atol=1e-3) and goal[2] == 0.4
    assert np.allclose(transform((0, 0, 0), a[[0, -1]]), [[0, 0], [2, 0.5]], atol=1e-3)

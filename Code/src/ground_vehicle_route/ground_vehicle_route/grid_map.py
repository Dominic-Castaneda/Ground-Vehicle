"""Occupancy grid built from lidar scans, and matching a scan to it."""
import math

import numpy as np
from scipy.ndimage import distance_transform_edt

from .geometry import transform, wrap


class GridMap:
    def __init__(self, size=24.0, cell=0.03, hit=0.85, miss=0.4, top=6.0, bottom=-3.0):
        self.cell, self.n = cell, int(round(size / cell))
        self.origin = -size / 2
        self.hit, self.miss, self.top, self.bottom = hit, miss, top, bottom
        self.odds = np.zeros((self.n, self.n), np.float32)      # [row = y, column = x]
        self.seen = np.zeros((self.n, self.n), bool)
        self.near = self.wide = None

    def index(self, pts):
        return np.floor((np.asarray(pts) - self.origin) / self.cell).astype(int)

    def inside(self, ij):
        return ((ij >= 0) & (ij < self.n)).all(-1)

    def add_scan(self, pose, pts, misses=None, reach=6.0):
        """pts: lidar hits, misses: ends of beams that hit nothing; both in the lidar frame."""
        ends = transform(pose, pts)
        rays = ends if misses is None or not len(misses) else np.vstack([ends, transform(pose, misses)])
        o = np.asarray(pose[:2])
        d = rays - o
        dist = np.hypot(d[:, 0], d[:, 1])
        steps = np.arange(0.12, reach, self.cell * 0.9)
        stop = np.minimum(dist, reach) - self.cell * 1.5
        p = o + (d / np.maximum(dist, 1e-6)[:, None])[:, None, :] * steps[None, :, None]
        ij = self.index(p[steps[None, :] < stop[:, None]])
        ij = ij[self.inside(ij)]
        hits = self.index(ends)
        hits = hits[self.inside(hits)]
        free = np.zeros_like(self.seen)
        free[ij[:, 1], ij[:, 0]] = True
        free[hits[:, 1], hits[:, 0]] = False
        self.odds[free] -= self.miss
        self.odds[hits[:, 1], hits[:, 0]] += self.hit
        np.clip(self.odds, self.bottom, self.top, out=self.odds)
        self.seen |= free
        self.seen[hits[:, 1], hits[:, 0]] = True

    @property
    def occupied(self):
        return self.odds > 0.8

    def refresh(self):
        """Smooth hills around the mapped surfaces, which the matching climbs."""
        occ = self.occupied
        d = distance_transform_edt(~occ).astype(np.float32) * self.cell if occ.any() else np.full(occ.shape, 9., np.float32)
        self.distance = d
        self.near = np.exp(-d ** 2 / (2 * 0.05 ** 2))
        self.wide = np.exp(-d ** 2 / (2 * 0.16 ** 2))

    def sample(self, field, pts):
        """Field value and slope at pts, bilinear."""
        u = (pts - self.origin) / self.cell - 0.5
        i = np.floor(u).astype(int)
        ok = ((i >= 0) & (i < self.n - 1)).all(-1)
        i = np.where(ok[:, None], i, 0)
        f = u - i
        a, b = field[i[:, 1], i[:, 0]], field[i[:, 1], i[:, 0] + 1]
        c, d = field[i[:, 1] + 1, i[:, 0]], field[i[:, 1] + 1, i[:, 0] + 1]
        fx, fy = f[:, 0], f[:, 1]
        v = (a * (1 - fx) + b * fx) * (1 - fy) + (c * (1 - fx) + d * fx) * fy
        gx = ((b - a) * (1 - fy) + (d - c) * fy) / self.cell
        gy = ((c - a) * (1 - fx) + (d - b) * fx) / self.cell
        return np.where(ok, v, 0), np.where(ok, gx, 0), np.where(ok, gy, 0)

    def match(self, pose, pts, wide=True):
        """Slide the scan until it lies on the map. Returns the pose and the share of points on a mapped surface."""
        p = np.array(pose, float)
        for field, turns in ((self.wide, 5 if wide else 0), (self.near, 8)):
            for _ in range(turns):
                w = transform(p, pts)
                m, gx, gy = self.sample(field, w)
                rx, ry = w[:, 0] - p[0], w[:, 1] - p[1]
                J = np.stack([gx, gy, -ry * gx + rx * gy], 1)
                H = J.T @ J + np.diag([1.0, 1.0, 1.0])
                step = np.linalg.solve(H, J.T @ (1 - m))
                step = np.clip(step, -0.06, 0.06)
                p += step
                p[2] = wrap(p[2])
                if np.abs(step).max() < 2e-4:
                    break
        m, _, _ = self.sample(self.near, transform(p, pts))
        return p, float((m > 0.3).mean())

    def search(self, pose, pts, reach=0.45, turn=math.radians(30)):
        """Find the vehicle when it was only put down roughly at the right place."""
        pts = pts[::max(1, len(pts) // 90)]
        xs = np.arange(-reach, reach + 1e-6, 0.06)
        gx, gy = np.meshgrid(xs, xs)
        shift = np.stack([gx.ravel(), gy.ravel()], 1)
        best = (-1, None)
        for a in np.arange(-turn, turn + 1e-6, math.radians(3)):
            w = transform((pose[0], pose[1], pose[2] + a), pts)
            ij = self.index(w[None] + shift[:, None])
            ok = self.inside(ij)
            ij = np.where(ok[..., None], ij, 0)
            score = np.where(ok, self.wide[ij[..., 1], ij[..., 0]], 0).mean(1)
            k = int(score.argmax())
            if score[k] > best[0]:
                best = (score[k], (pose[0] + shift[k, 0], pose[1] + shift[k, 1], wrap(pose[2] + a)))
        return best[1]

"""Find a way around something standing on the route, and where to join the route again."""
import heapq
import math

import numpy as np
from scipy.ndimage import distance_transform_edt

from .route import Path

CELL = 0.05
HARD = 0.21        # the vehicle's middle never gets closer than this (half diagonal is 0.16)
SOFT = 0.42        # up to here it prefers to stay further away
MOVES = [(dx, dy, math.hypot(dx, dy)) for dx in (-1, 0, 1) for dy in (-1, 0, 1) if dx or dy]


def plan(pose, route, s_from, solid, unknown_ok=True, window=3.2):
    """solid(points) -> True where something stands. Returns (Path, s where it joins the route) or None."""
    n = int(2 * window / CELL) + 1
    ox, oy = pose[0] - window, pose[1] - window
    gx, gy = np.meshgrid(np.arange(n) * CELL + ox, np.arange(n) * CELL + oy)
    blocked = solid(np.stack([gx.ravel(), gy.ravel()], 1)).reshape(n, n)
    d = distance_transform_edt(~blocked) * CELL if blocked.any() else np.full((n, n), 9.0)
    cost = 1 + 4 * np.clip((SOFT - d) / (SOFT - HARD), 0, 1) ** 2
    c0 = n // 2
    # it may start closer than HARD: let it leave, but never through the thing itself
    r0 = np.hypot(gx - pose[0], gy - pose[1])
    ok = (d > HARD) | ((r0 < 0.20) & (d > 0.10))
    cost = np.where(ok, np.where(d <= HARD, 8, cost), np.inf)

    dist = np.full((n, n), np.inf)
    prev = np.full((n, n), -1, int)
    dist[c0, c0] = 0
    heap = [(0.0, c0, c0)]
    cl, dl = cost.tolist(), dist.tolist()
    while heap:
        g, r, c = heapq.heappop(heap)
        if g > dl[r][c]:
            continue
        for dx, dy, L in MOVES:
            a, b = r + dy, c + dx
            if 0 <= a < n and 0 <= b < n:
                h = g + L * CELL * cl[a][b]
                if h < dl[a][b]:
                    dl[a][b] = h
                    prev[a, b] = r * n + c
                    heapq.heappush(heap, (h, a, b))

    best = None
    for s in np.arange(s_from, min(route.length, s_from + 3.0) + 1e-6, 0.05):
        x, y = route.at(s)
        c, r = int(round((x - ox) / CELL)), int(round((y - oy) / CELL))
        if not (0 <= r < n and 0 <= c < n) or not np.isfinite(dl[r][c]) or d[r, c] < HARD + 0.04:
            continue
        total = dl[r][c] + 0.25 * (route.length - s)          # soon back on the route beats cutting corners
        if best is None or total < best[0]:
            best = (total, s, r, c)
    if best is None:
        return None
    _, s, r, c = best
    cells = [(r, c)]
    while prev[r, c] >= 0:
        r, c = divmod(int(prev[r, c]), n)
        cells.append((r, c))
    pts = np.array([[ox + c * CELL, oy + r * CELL] for r, c in cells[::-1]])
    pts[0], pts[-1] = pose[:2], route.at(s)
    if len(pts) > 3:                                          # round off the grid corners where there is room
        for _ in range(12):
            q = pts.copy()
            q[1:-1] = 0.5 * pts[1:-1] + 0.25 * (pts[:-2] + pts[2:])
            i = np.clip(((q[:, 1] - oy) / CELL).round().astype(int), 0, n - 1)
            j = np.clip(((q[:, 0] - ox) / CELL).round().astype(int), 0, n - 1)
            pts = np.where((d[i, j] > HARD)[:, None], q, pts)
    if len(pts) < 2:
        return None
    tail = route.at(np.arange(s + 0.05, min(route.length, s + 0.5), 0.05))
    return Path(np.vstack([pts, tail]) if len(tail) else pts), float(min(route.length, s + (0.45 if len(tail) else 0)))

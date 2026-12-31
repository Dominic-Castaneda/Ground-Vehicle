"""The taught route: a line of poses, how far along it the vehicle is, and saving it."""
import numpy as np
import yaml
from scipy.ndimage import gaussian_filter1d


class Path:
    def __init__(self, xy):
        xy = np.asarray(xy, float)
        keep = np.r_[True, np.hypot(*np.diff(xy, axis=0).T) > 1e-4]
        self.xy = xy[keep]
        self.s = np.r_[0, np.cumsum(np.hypot(*np.diff(self.xy, axis=0).T))]
        self.length = float(self.s[-1])

    def at(self, s):
        s = np.clip(s, 0, self.length)
        return np.stack([np.interp(s, self.s, self.xy[:, 0]), np.interp(s, self.s, self.xy[:, 1])], -1)

    def heading(self, s, d=0.05):
        a, b = self.at(max(0, s - d)), self.at(min(self.length, s + d))
        return float(np.arctan2(b[1] - a[1], b[0] - a[0]))

    def progress(self, p, lo, hi):
        """Closest spot on the path between lo and hi, so a route that crosses itself still works."""
        s = np.arange(max(0, lo), min(self.length, hi) + 0.01, 0.01)
        if not len(s):
            return self.length, 0.0
        d = np.hypot(*(self.at(s) - np.asarray(p[:2])).T)
        k = int(d.argmin())
        return float(min(s[k], self.length)), float(d[k])


def clean(points, step=0.05):
    """Even spacing and light smoothing of the recorded points; the two ends stay put."""
    p = Path(points)
    s = np.linspace(0, p.length, max(4, int(round(p.length / step)) + 1))
    xy = p.at(s)
    out = gaussian_filter1d(xy, 2.0, axis=0, mode='nearest')
    ramp = np.clip(np.minimum(s, p.length - s) / 0.3, 0, 1)[:, None]
    return xy * (1 - ramp) + out * ramp


def save(file, xy, start, goal):
    data = dict(frame='map', length_m=round(Path(xy).length, 3), start=[round(float(v), 4) for v in start],
                destination=[round(float(v), 4) for v in goal], points=[[round(float(a), 4), round(float(b), 4)] for a, b in xy])
    with open(file, 'w') as f:
        yaml.safe_dump(data, f, default_flow_style=None, sort_keys=False)


def load(file):
    with open(file) as f:
        d = yaml.safe_load(f)
    return np.array(d['points']), np.array(d['start']), np.array(d['destination'])

import numpy as np

class CurvedNavigator:
    def __init__(self):
        self.waypoints = []
        self.curve_pts = []
        self.arc_lengths = []
        self.total_length = 0.0
        self.dist_traveled = 0.0
        self.speed = 65.0

    def add_point(self, x, y):
        self.waypoints.append((float(x), float(y)))
        self._rebuild_curve()

    def clear(self):
        self.waypoints = []
        self.curve_pts = []
        self.arc_lengths = []
        self.total_length = 0.0
        self.dist_traveled = 0.0

    def _catmull_rom(self, p0, p1, p2, p3, steps=25):
        t = np.linspace(0, 1, steps, endpoint=False)[:, None]
        p0, p1, p2, p3 = map(lambda p: np.array(p, dtype=float), (p0, p1, p2, p3))
        return 0.5 * ((2 * p1) + (-p0 + p2) * t + (2 * p0 - 5 * p1 + 4 * p2 - p3) * (t**2) + (-p0 + 3 * p1 - 3 * p2 + p3) * (t**3))

    def _rebuild_curve(self):
        n = len(self.waypoints)
        if n < 2:
            self.curve_pts = list(self.waypoints)
            self.total_length = 0.0
            return
        pts = []
        for i in range(n):
            p0 = self.waypoints[(i - 1) % n]
            p1 = self.waypoints[i]
            p2 = self.waypoints[(i + 1) % n]
            p3 = self.waypoints[(i + 2) % n]
            pts.extend(self._catmull_rom(p0, p1, p2, p3, steps=30))
        pts.append(pts[0])
        self.curve_pts = np.array(pts)
        diffs = np.diff(self.curve_pts, axis=0)
        seg_lens = np.hypot(diffs[:, 0], diffs[:, 1])
        self.arc_lengths = np.concatenate(([0.0], np.cumsum(seg_lens)))
        self.total_length = float(self.arc_lengths[-1])

    def step(self, dt):
        if len(self.curve_pts) < 2 or self.total_length < 1.0:
            return None
        self.dist_traveled = (self.dist_traveled + self.speed * dt) % self.total_length
        idx = int(np.searchsorted(self.arc_lengths, self.dist_traveled)) - 1
        idx = max(0, min(idx, len(self.curve_pts) - 2))
        seg_start = self.arc_lengths[idx]
        seg_len = self.arc_lengths[idx + 1] - seg_start
        frac = (self.dist_traveled - seg_start) / (seg_len + 1e-6)
        pos = self.curve_pts[idx] * (1.0 - frac) + self.curve_pts[idx + 1] * frac
        return float(pos[0]), float(pos[1])

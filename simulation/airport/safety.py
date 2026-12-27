"""Synthetic apron scan, foreground clustering and independent safety limits."""

from math import cos, sin, sqrt, hypot, radians, isfinite


def scan(state, objects, worker):
    """Front 180 degree scanner. First returns from static boxes and a moving disc."""
    x, y, a = state[:3]
    x, y = x + 3.7 * cos(a), y + 3.7 * sin(a)
    rx, ry = worker[0] - x, worker[1] - y
    cloud = []
    for i in range(-360, 361):
        angle = a + radians(i / 4)
        c, s = cos(angle), sin(angle)
        depth = 35.0
        for _, ox, oy, l, w in objects:
            if abs(ox - x) > 35 + l / 2 or abs(oy - y) > 35 + w / 2:
                continue
            t1, t2 = sorted(
                ((ox - x - l / 2) / (c or 1e-12), (ox - x + l / 2) / (c or 1e-12))
            )
            u1, u2 = sorted(
                ((oy - y - w / 2) / (s or 1e-12), (oy - y + w / 2) / (s or 1e-12))
            )
            if max(t1, u1, 0) <= min(t2, u2, depth):
                depth = max(t1, u1, 0)
        along, side = c * rx + s * ry, c * ry - s * rx
        if along > 0 and abs(side) <= 0.31:
            depth = min(depth, along - sqrt(0.31**2 - side**2))
        if 0 < depth < 35:
            cloud.append((x + c * depth, y + s * depth))
    return cloud


def detect(cloud, objects):
    groups = []
    for x, y in cloud:
        if any(
            abs(x - ox) <= l / 2 + 0.03 and abs(y - oy) <= w / 2 + 0.03
            for _, ox, oy, l, w in objects
        ):
            continue
        if not groups or hypot(x - groups[-1][-1][0], y - groups[-1][-1][1]) > 0.32:
            groups.append([])
        groups[-1].append((x, y))
    return [
        (sum(xs) / len(xs), sum(ys) / len(ys))
        for g in groups
        if len(g) >= 3
        for xs, ys in [list(zip(*g))]
        if 0.16 < hypot(max(xs) - min(xs), max(ys) - min(ys)) < 1.1
    ]


class Guard:
    """Limits for the fixture only. Stop latches require a new mission."""

    def __init__(self, angles=(15, 32), loads=(36, 72)):
        self.limits = {"ANGLE": angles, "LOAD": loads}
        self.warnings = set()
        self.trip = None

    def update(self, angle, kn, stale=False):
        if stale or angle is None or not all(map(isfinite, (angle, kn))):
            self.trip = self.trip or "SENSOR"
            return
        for name, value in [("ANGLE", abs(angle)), ("LOAD", abs(kn))]:
            warn, stop = self.limits[name]
            if value >= stop:
                self.trip = self.trip or name
            if value >= warn:
                self.warnings.add(name)
            elif value < warn * 0.88:
                self.warnings.discard(name)


class Crossing:
    def __init__(self):
        self.hold = False
        self.seen = False

    def update(self, candidates, x, target_y):
        for px, py in candidates:
            if 0 < px - x < 30 and abs(py - target_y) < 22:
                self.hold = self.seen = True
                break
        else:
            # Losing the target cannot release the brakes. This crossing is south to north.
            if any(
                22 <= py - target_y < 26 and x < px < x + 30 for px, py in candidates
            ):
                self.hold = False
        return self.hold

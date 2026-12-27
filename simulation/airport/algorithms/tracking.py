"""One-to-one range track association and conservative crosswalk occupancy."""

from dataclasses import dataclass
from math import hypot


@dataclass
class Track:
    id: int
    x: float
    y: float
    vx: float = 0.0
    vy: float = 0.0
    misses: int = 0

    def predict(self, seconds):
        return self.x + seconds * self.vx, self.y + seconds * self.vy


class Tracker:
    def __init__(self):
        self.active = {}
        self.serial = 0

    def update(self, points, dt=0.2):
        matches = []
        for tid, t in self.active.items():
            x, y = t.predict(dt)
            for i, (px, py) in enumerate(points):
                error = hypot(px - x, py - y)
                if error < 0.85 + 0.15 * t.misses:
                    matches.append((error, tid, i))
        used = set()
        assigned = set()
        for _, tid, i in sorted(matches):
            if tid in assigned or i in used:
                continue
            assigned.add(tid)
            used.add(i)
            t = self.active[tid]
            x, y = points[i]
            t.vx = 0.7 * t.vx + 0.3 * (x - t.x) / dt
            t.vy = 0.7 * t.vy + 0.3 * (y - t.y) / dt
            t.x, t.y = x, y
            t.misses = 0
        for tid, t in list(self.active.items()):
            if tid not in assigned:
                t.misses += 1
                t.x, t.y = t.predict(dt)
                if t.misses > 4:
                    del self.active[tid]
        for i, (x, y) in enumerate(points):
            if i not in used:
                self.serial += 1
                self.active[self.serial] = Track(self.serial, x, y)
        return list(self.active.values())


class Crossing:
    """This surveyed crossing runs south to north. Loss never clears a hold."""

    def __init__(self):
        self.pending = set()
        self.seen = False

    @property
    def hold(self):
        return bool(self.pending)

    def update(self, tracks, x, target_y):
        for t in tracks:
            if t.misses or not 0 < t.x - x < 30:
                continue
            if abs(t.y - target_y) < 22:
                self.pending.add(t.id)
                self.seen = True
            elif t.y - target_y >= 22:
                self.pending.discard(t.id)
        return self.hold

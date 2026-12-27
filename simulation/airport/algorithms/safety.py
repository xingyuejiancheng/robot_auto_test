"""Independent protection and lidar segmentation."""

from math import hypot, isfinite, sqrt
from .planning import move, sweep


def detect(cloud, objects):
    groups = []
    for x, y in cloud:
        if any(
            abs(x - ox) <= l / 2 + 0.15 and abs(y - oy) <= w / 2 + 0.15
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

    def __init__(
        self,
        angles=(15, 32),
        loads=(36, 72),
        *,
        speed=2.2,
        warning_speed=1.45,
        braking=0.8,
        latency=0.4
    ):
        self.speed, self.warning_speed = speed, warning_speed
        self.braking, self.latency = braking, latency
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

    def braking_distance(self, speed):
        """Constant deceleration plus reaction time, before the fixture margin."""
        return speed**2 / (2 * self.braking) + abs(speed) * self.latency

    @property
    def speed_limit(self):
        if self.trip:
            return 0.0
        return self.warning_speed if self.warnings else self.speed

    def limit(self, command, delta, speed, state, objects, goal_x, hold):
        if not (isfinite(command) and isfinite(delta)):
            self.trip = self.trip or "SENSOR"
            return 0.0
        # Project a braking corridor along the current curvature.
        predicted = state
        for _ in range(6):
            next_state = move(
                predicted,
                (self.braking_distance(speed) + 0.3) / 6,
                delta,
            )
            if sweep(predicted, next_state, objects)[0] < 0.5:
                self.trip = self.trip or "CLEARANCE"
            predicted = next_state
        remaining = goal_x - state[0]
        target = min(
            command,
            self.speed_limit,
            max(0, sqrt(max(0, 1.1 * (remaining - 0.04) + 0.11**2)) - 0.11),
            max(0, 1.1 * remaining),
        )
        if self.trip or hold:
            target = 0.0
        return max(0.0, target)

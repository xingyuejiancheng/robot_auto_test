"""Airport route library, articulated kinematics and conservative planar envelopes."""

from math import atan, cos, hypot, sin, tan, ceil, degrees, pi, remainder
from .vehicle import BASE, OFFSET, MAIN

GOAL = 160.0
STANDS = {"A12": 32.0, "B07": -32.0}
INITIAL = (0.0, 0.0, 0.0, -OFFSET, 0.0, 0.0, -OFFSET, 0.0, 0.0)
# Link pose index, part name, longitudinal centre, length, full width.
PARTS = (
    (0, "tug", 1.46, 4.9, 2.8),
    (3, "cradle", 0, 2.12, 2.8),
    (6, "nosegear", 0, 1.2, 1.2),
    (6, "fuselage", -14.1, 38.6, 6.0),
    (6, "engines", -9.6, 5.6, 13.6),
    (6, "wings", -13.7, 10.6, 35.6),
    (6, "tail", -29, 8.8, 14),
)


def apron(stand, blocked=False):
    side = 1 if STANDS[stand] > 0 else -1
    objects = [
        ("terminal", 186, 0, 18, 142),
        ("hangar", 26, 69, 41, 14),
        ("cargo", 66, 0, 9, 8),
        ("stairs", 68, side * 9, 6, 4),
        ("tanker", 109, side * 56, 10, 4),
        ("bus", 142, side * 8, 12, 3),
        ("belt", 159, side * 51, 6, 3),
        ("barrier", 98, -side * 12, 14, 4),
    ]
    if blocked:
        objects.append(("closed", 100, 0, 5, 125))
    return objects


def clearance(state, obstacles):
    """Lower bound on separation using four separating axes for each OBB/AABB."""
    worst = (1e6, "", "")
    for i, name, offset, l, w in PARTS:
        x, y, a = state[i : i + 3]
        c, s = cos(a), sin(a)
        x, y = x + offset * c, y + offset * s
        for obj, ox, oy, sx, sy in obstacles:
            dx, dy = ox - x, oy - y
            gap = max(
                abs(dx) - (l * abs(c) + w * abs(s) + sx) / 2,
                abs(dy) - (l * abs(s) + w * abs(c) + sy) / 2,
                abs(c * dx + s * dy) - (l + sx * abs(c) + sy * abs(s)) / 2,
                abs(c * dy - s * dx) - (w + sx * abs(s) + sy * abs(c)) / 2,
            )
            worst = min(worst, (gap, name, obj))
    return worst


def sweep(a, b, objects, person=None):
    # Consecutive Gazebo samples can straddle the +/-pi yaw boundary.
    # Interpolate the small physical turn, including the independent jet yaw.
    if any(abs(b[i] - a[i]) > pi for i in (2, 5, 8)):
        b = list(b)
        for i in (2, 5, 8):
            b[i] = a[i] + remainder(b[i] - a[i], 2 * pi)
    # Bound corner travel per interval.
    travel = max(
        hypot(b[i] - a[i], b[i + 1] - a[i + 1]) + r * abs(b[i + 2] - a[i + 2])
        for i, r in ((0, 4), (3, 6), (6, 35))
    )
    if person:
        travel += hypot(person[1][0] - person[0][0], person[1][1] - person[0][1])
    count = max(1, ceil(travel / 0.4))
    worst = (1e6, "", "")
    for j in range(count):
        u = (j + 0.5) / count
        state = tuple(x + u * (y - x) for x, y in zip(a, b))
        obs = objects
        if person:
            px, py = (x + u * (y - x) for x, y in zip(*person))
            obs = objects + [("pedestrian", px, py, 0.7, 0.7)]
        gap, part, obj = clearance(state, obs)
        worst = min(worst, (gap - travel / (2 * count), part, obj))
    return worst


def move(state, ds, delta):
    x, y, t, _, _, _, _, _, a = state
    turn = ds * tan(delta) / BASE
    # No lateral slip at the aircraft main gear. The cup rotates with the tug.
    da = (ds * sin(t - a) - OFFSET * turn * cos(t - a)) / MAIN
    x, y = x + ds * cos(t + turn / 2), y + ds * sin(t + turn / 2)
    t, a = t + turn, a + da
    hx, hy = x - OFFSET * cos(t), y - OFFSET * sin(t)
    return x, y, t, hx, hy, t, hx, hy, a


def path_at(x, goal, route):
    start, length = route
    u = max(0, min(1, (x - start) / length))
    return (
        x,
        goal * u**3 * (10 - 15 * u + 6 * u * u),
        atan(goal * 30 * u * u * (1 - u) ** 2 / length),
    )


def plan(stand, objects):
    """Try the gentlest connectors first, reject collisions including wing sweep."""
    goal = STANDS[stand]
    rejected = []
    for route in [(20, 94), (10, 86), (3, 78), (0, 70), (0, 62), (0, 54)]:
        state = INITIAL
        for k in range(1, int(GOAL * 2) + 1):
            x, y, t = path_at(k * 0.5, goal, route)
            ds = hypot(x - state[0], y - state[1])
            p = move(state, ds, atan((t - state[2]) * BASE / ds))
            gap, part, obj = sweep(state, p, objects)
            if gap < 1.5 or abs(degrees(p[5] - p[8])) > 32:
                rejected.append([route, part, obj, round(gap, 2)])
                break
            state = p
        else:
            return route, rejected
    return None, rejected

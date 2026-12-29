"""Bounded signed search in the requested rear-axle frame (metres, radians)."""
from dataclasses import dataclass
from math import atan, atan2, cos, sin, tan, hypot, ceil, radians, isfinite
from .planning import move, sweep
from .vehicle import BASE, OFFSET


def wrap(a):
    return atan2(sin(a), cos(a))


@dataclass(frozen=True)
class Stand:
    x: float
    y: float
    yaw: float

    def __post_init__(self):
        if not all(map(isfinite, (self.x, self.y, self.yaw))):
            raise ValueError("Invalid stand pose")

    def matches(self, state):
        nose = self.x - OFFSET*cos(self.yaw), self.y - OFFSET*sin(self.yaw)
        return (hypot(state[0]-self.x, state[1]-self.y) < .4
                and hypot(state[6]-nose[0], state[7]-nose[1]) < .4
                and all(abs(wrap(state[i]-self.yaw)) < radians(1.5) for i in (2, 8)))


def connector(state, goal, length, lateral, slope, distance, shift, objects):
    # Quintic Hermite interpolant with a free lateral displacement at midpoint.
    # Integrate the actual train, including the straight settling segment.
    path = []
    count = ceil(distance/.5)
    dx = distance/count
    for i in range(count):
        u = min(1., (i+1)*dx/length)
        v = 1-u
        dy = (30*lateral*u*u*v*v/length + slope*v*v*(1+2*u-15*u*u)
              + shift*192*u*u*v*v*(1-2*u)/length)
        turn = wrap(goal.yaw + atan(dy) - state[2])
        ds = dx / max(.1, cos(state[2]+turn/2-goal.yaw))
        steer = atan(BASE*turn/ds)
        if abs(steer) > .31:
            return
        nxt = move(state, ds, steer)
        if abs(nxt[2]-nxt[8]) >= radians(31) or sweep(state, nxt, objects)[0] < 1.5:
            return
        path.append((ds, steer, nxt))
        state = nxt
    if goal.matches(state):
        return path


def forward_search(state, goal, objects):
    x, y = goal.x-state[0], goal.y-state[1]
    c, s = cos(goal.yaw), sin(goal.yaw)
    distance, lateral = x*c+y*s, y*c-x*s
    angle = wrap(state[2]-goal.yaw)
    if distance <= 0 or abs(angle) > radians(65):
        return None
    for shift in (0, 6, -6, 12, -12, 20, -20, 26, -26, 32, -32, 40, -40):
        for fraction in (.65, .55, .75, .85, 1., .45):
            path = connector(state, goal, distance*fraction, lateral, tan(angle),
                             distance, shift, objects)
            if path:
                return path
    return None


def bend(angle, direction):
    """Invert the discrete articulation dynamics for a zero-to-zero bend."""
    from .vehicle import MAIN
    from math import pi
    if abs(angle) < 1e-8:
        return []
    ds = .2*direction
    n = ceil((18 + 53*abs(angle))/.2)
    weights = [min(i, n-i, 75)/75 for i in range(n+1)]

    def controls(peak):
        beta = 0.
        for weight in weights[1:]:
            nxt = peak*weight
            turn = ((nxt-beta)*MAIN + ds*sin(beta))/(MAIN + OFFSET*cos(beta))
            yield turn
            beta = nxt

    low, high = -.52, .52
    for _ in range(38):
        peak = (low+high)/2
        if direction*(sum(controls(peak))-angle) < 0:
            low = peak
        else:
            high = peak
    return [(ds, atan(BASE*t/ds)) for t in controls(peak)]


def line(distance):
    if abs(distance) < 1e-7:
        return []
    n = ceil(abs(distance)/.2)
    return [(distance/n, 0.)]*n


def signed_search(state, goal, objects):
    """Enumerate signed bends. Solve the straight distances by vector projection."""
    from .vehicle import MAIN
    from .planning import clearance
    from .rtk import train_state
    from itertools import chain
    if clearance(train_state((goal.x, goal.y, goal.yaw), 0, OFFSET), objects)[0] < 1.5:
        return None
    prefix = []
    # Recover alignment before changing direction, including mid-turn replans.
    beta = state[2]-state[8]
    n = ceil(abs(beta)*180) if abs(beta) > 1e-8 else 0
    for i in range(n):
        b = state[2]-state[8]
        turn = ((beta*(1-(i+1)/n)-b)*MAIN + .2*sin(b))/(MAIN+OFFSET*cos(b))
        steer = atan(BASE*turn/.2)
        nxt = move(state, .2, steer)
        if abs(steer) > .31 or sweep(state, nxt, objects)[0] < 1.5:
            return None
        prefix.append((.2, steer, nxt))
        state = nxt
    x, y, yaw = state[:3]
    dx, dy = goal.x-x, goal.y-y
    angle = wrap(goal.yaw-yaw)
    candidates = []
    if abs(angle) < .005 and abs(dx*sin(yaw)-dy*cos(yaw)) < .06:
        distance = dx*cos(yaw)+dy*sin(yaw)
        candidates.append((abs(distance), (distance, [], 0., [], 0.)))
    for mid in (angle, radians(45), radians(-45), radians(90), radians(-90),
                radians(135), radians(-135), radians(25), radians(-25)):
        det = sin(mid)
        if abs(det) < .1:
            continue
        for d1, d2 in ((1, 1), (-1, -1), (1, -1), (-1, 1)):
            first = bend(mid, d1)
            second = bend(wrap(angle-mid), d2)
            end = state
            for ds, steer in chain(first, second):
                end = move(end, ds, steer)
            for tail in (0., 20., -20., 45., -45.):
                rx = goal.x-end[0]-tail*cos(goal.yaw)
                ry = goal.y-end[1]-tail*sin(goal.yaw)
                a = (rx*sin(yaw+mid)-ry*cos(yaw+mid))/det
                b = (ry*cos(yaw)-rx*sin(yaw))/det
                cost = abs(a)+abs(b)+abs(tail)+.2*(len(first)+len(second))
                if cost <= hypot(dx, dy)+250:
                    candidates.append((cost, (a, first, b, second, tail)))
    for _, (a, first, b, second, tail) in sorted(candidates, key=lambda c: c[0]):
        path = prefix.copy()
        pose = state
        for ds, steer in chain(line(a), first, line(b), second, line(tail)):
            nxt = move(pose, ds, steer)
            if (abs(steer) > .31 or abs(nxt[2]-nxt[8]) >= radians(31)
                    or sweep(pose, nxt, objects)[0] < 1.5):
                break
            path.append((ds, steer, nxt))
            pose = nxt
        else:
            if goal.matches(pose):
                return path
    return None


def search(state, goal, objects):
    route = forward_search(state, goal, objects) or signed_search(state, goal, objects)
    if route is not None:
        return route
    # On a long reverse approach, split at an off-axis waypoint to permit
    # four bends around a persistent closure and return to the docking line.
    c, s = cos(goal.yaw), sin(goal.yaw)
    length = (state[0]-goal.x)*c + (state[1]-goal.y)*s
    if length > 145 and objects:
        for offset in (30., -30., 40., -40.):
            middle = Stand(goal.x + .6*length*c - offset*s,
                           goal.y + .6*length*s + offset*c, goal.yaw)
            first = signed_search(state, middle, objects)
            if first:
                second = signed_search(first[-1][2], goal, objects)
                if second:
                    return first + second
    return None

"""Bounded forward search in the requested rear-axle frame (metres, radians)."""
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


def search(state, goal, objects):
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

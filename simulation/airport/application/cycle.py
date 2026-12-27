"""One measurement/decision cycle. No middleware, clock, truth or actuator access."""

from dataclasses import dataclass
from math import isfinite, radians
from typing import Protocol

from ..algorithms.rtk import train_state
from ..algorithms.tracking import Tracker, Crossing
from ..algorithms.vehicle import OFFSET
from .profile import make_guard


class Controller(Protocol):
    def control(self, pose, joint, speed, points) -> tuple[float, float, bool]:
        """Return forward speed (m/s), equivalent steering (rad) and completion."""


@dataclass(frozen=True)
class Frame:
    now: float
    fix: tuple | None
    scan_pose: tuple | None
    scan: tuple | None
    rgb: tuple | None
    load_stamp: float
    angle_deg: float
    peak_kn: float
    speed: float


@dataclass(frozen=True)
class Decision:
    candidates: list
    hits: list
    tracks: list
    hold: bool
    stale: bool
    command: float
    steering: float
    target: float


class Cycle:
    def __init__(
        self,
        profile,
        fusion,
        objects=(),
        goal=None,
        controller: Controller | None = None,
    ):
        self.timing = profile["timing"]
        self.guard = make_guard(profile)
        self.fusion, self.objects, self.goal = fusion, objects, goal
        self.controller = controller
        self.tracker = Tracker()
        self.crossing = Crossing()
        self.arrived = False
        self.last = 0.0
        self.previous = None

    def step(self, f, *, speed_bound=0.0):
        timing = self.timing
        dt = 0.2 if self.previous is None else f.now - self.previous
        self.previous = f.now
        stale = (
            not f.rgb
            or not f.scan
            or f.scan_pose is None
            or not 0 <= f.now - f.load_stamp <= timing["state_age"]
            or not 0 <= f.now - f.rgb[0] <= timing["image_age"]
            or not 0 <= f.now - f.scan[0] <= timing["image_age"]
            or abs(f.scan[0] - f.rgb[0]) > timing["pair_skew"]
            or not isfinite(f.speed)
            or not 0 < dt <= 1
        )
        guard = self.guard
        if f.fix is None:
            guard.trip = guard.trip or "RTK"
        guard.update(f.angle_deg, f.peak_kn, stale)
        candidates, hits = ([], [])
        if not stale and f.fix is not None:
            candidates, hits = self.fusion.project(
                f.scan_pose, f.scan, f.rgb[1], self.objects
            )
        tracks = self.tracker.update(candidates, dt if 0 < dt <= 1 else 0.2)
        hold = False
        if self.goal and f.fix is not None:
            hold = self.crossing.update(tracks, f.fix[0], self.goal[1])
        command, delta, target = 0.0, self.last, 0.0
        if self.controller and self.goal and not guard.trip and not self.arrived:
            predicted = [
                t.predict(horizon) for t in tracks for horizon in (0.0, 0.5, 1.0)
            ]
            command, delta, self.arrived = self.controller.control(
                f.fix, radians(-f.angle_deg), f.speed, predicted
            )
            if not all(map(isfinite, (command, delta))) or command < 0:
                guard.trip = "CONTROL"
                command, delta = 0.0, self.last
            self.last = delta
            state = train_state(f.fix, f.angle_deg, OFFSET)
            target = guard.limit(
                command,
                delta,
                max(speed_bound, f.speed),
                state,
                self.objects,
                self.goal[0],
                hold or self.arrived,
            )
        return Decision(candidates, hits, tracks, hold, stale, command, delta, target)

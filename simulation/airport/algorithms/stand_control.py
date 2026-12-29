"""Sensor processing and MPPI path following for the continuous Gazebo mission."""

from itertools import groupby
from math import cos, hypot, pi, radians, sin, sqrt, tan

from .perception import Fusion
from .pushback import STEP_M, Controller
from .routing import search, wrap
from .tracking import Tracker
from .vehicle import OFFSET, SCANNER_X


def docking(rgb, fov, camera_x, tag_x):
    """Monocular range and lateral offset from the surveyed 460 mm green panel."""
    import cv2

    mask = cv2.inRange(rgb, (0, 115, 0), (55, 255, 55))
    regions = cv2.connectedComponentsWithStats(mask, 8)[2][1:]
    parts = [
        (int(x), int(y), int(w), int(h))
        for x, y, w, h, area in regions
        if area >= 40 and 1.8 <= w / h <= 2.6 and area > 0.85 * w * h
    ]
    if len(parts) != 1:
        return None
    x, _y, w, _h = parts[0]
    focal = rgb.shape[1] / (2 * tan(fov / 2))
    depth = 0.46 * focal / w
    return {
        "gap": depth - camera_x - OFFSET + tag_x,
        "lateral": (x + w / 2 - rgb.shape[1] / 2) * depth / focal,
        "box": parts[0],
    }


class TailWatch:
    """Surveyed south-to-north crossing. Never clear a pending stop on track loss."""

    def __init__(self):
        self.fusion = Fusion()
        self.tracker = Tracker()
        self.pending = set()
        self.clear = 0

    def update(self, state, distance, lidar, image, objects):
        yaw = state[8] + pi
        x = state[6] + (distance - SCANNER_X) * cos(yaw)
        y = state[7] + (distance - SCANNER_X) * sin(yaw)
        points, hits = self.fusion.project((x, y, yaw), lidar, image, objects)
        tracks = self.tracker.update(points)
        for track in tracks:
            if track.misses:
                continue
            if track.y > 22:
                self.pending.discard(track.id)
                continue
            visual = any(
                h["score"] > 0 and hypot(h["position"][0] - track.x, h["position"][1] - track.y) < 0.5
                for h in hits
            )
            for dt in (0, 1, 2):
                px, py = track.predict(dt)
                along = (px - x) * cos(yaw) + (py - y) * sin(yaw) - SCANNER_X
                cross = (py - y) * cos(yaw) - (px - x) * sin(yaw)
                if 0 < along < 26 and abs(cross) < (11 if visual else 6):
                    self.pending.add(track.id)
        self.clear = 0 if self.pending else self.clear + 1
        return {
            "points": points,
            "hits": hits,
            "pending": sorted(self.pending),
            "hold": bool(self.pending) or self.clear < 4,
        }


def legs_from_steps(state, steps):
    """Resample signed steps onto the spatial grid expected by the controller."""
    legs = []
    for direction, group in groupby(steps, lambda p: 1 if p[0] > 0 else -1):
        path = []
        along = next_s = 0.0
        for ds, steering, nxt in group:
            length = abs(ds)
            while next_s < along + length - 1e-8:
                u = (next_s - along) / length
                pose = tuple(a + u * (b - a) for a, b in zip(state, nxt))
                path.append((pose, steering))
                next_s += STEP_M
            along += length
            state = nxt
        path.append((state, 0.0))
        legs.append((direction, path))
    return legs


class Pilot:
    def __init__(self, state, goal, objects):
        self.steps = search(state, goal, objects)
        self.legs = legs_from_steps(state, self.steps or [])
        # Select the cruise cap at rest. A short straight between two bends
        # must not trigger a new acceleration / braking cycle under side load.
        # Gear changes are the next points at which the train stops fully.
        self.cruise = [
            0.8 if any(abs(ref[2] - ref[8]) >= radians(15) for ref, _ in path) else 1.4
            for _, path in self.legs
        ]
        self.controller = Controller()
        self.leg = self.index = self.stable = 0
        self.done = False

    @property
    def service_braking(self):
        return 0.4 if self.cruise[self.leg] == 0.8 else 0.8

    def command(self, state, steering, stopped, hold):
        direction, path = self.legs[self.leg]
        self.index = min(
            range(self.index, min(len(path), self.index + 8)),
            key=lambda i: hypot(state[0] - path[i][0][0], state[1] - path[i][0][1]),
        )
        remaining = STEP_M * (len(path) - 1 - self.index)
        if hold:
            self.stable = 0
            return 0.0, steering
        if remaining == 0:
            self.stable = self.stable + 1 if stopped else 0
            if self.stable >= 4:
                if self.leg == len(self.legs) - 1:
                    self.done = True
                else:
                    self.leg += 1
                    self.index = self.stable = 0
            return 0.0, 0.0
        pose = list(state)
        for i in (2, 8):
            ref = path[self.index][0][i]
            pose[i] = ref + wrap(state[i] - ref)
        steer, _ = self.controller.solve(pose, path, self.index, direction, steering)
        # Reserve travel for discretisation and control latency on slow legs.
        factor = min(0.83, 1.7 * self.service_braking)
        return direction * min(self.cruise[self.leg], sqrt(factor * remaining), remaining), steer

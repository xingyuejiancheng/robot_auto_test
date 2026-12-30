"""Geometry and measured motion for the passenger apron replay. No simulation inputs."""

import gzip
import hashlib
import itertools
import json
from math import cos, pi, sin

import numpy as np

from ..adapters.apron import (
    ASPHALT,
    BLACK,
    CHALK,
    DARK,
    GLASS,
    IVORY,
    JET,
    ORANGE,
    PANE,
    RED,
    STEEL,
    TYRE,
    YELLOW,
    Mesh,
    airliner,
    apron_mesh,
)
from ..algorithms.routing import Stand
from ..algorithms.vehicle import BASE, OFFSET, TRACK, R
from ..application.stand_verify import verify
from ..assets import prepare
from .stand_report import read_run

NAVY = "163844"
GOLD = "ffad0a"
METAL = "88959d"


def pose(x=0.0, y=0.0, z=0.0, roll=0.0, pitch=0.0, yaw=0.0):
    c, s, p, q, u, v = cos(yaw), sin(yaw), cos(pitch), sin(pitch), cos(roll), sin(roll)
    return np.array(
        [
            [c * p, c * q * v - s * u, c * q * u + s * v, x],
            [s * p, s * q * v + c * u, s * q * u - c * v, y],
            [-q, p * v, p * u, z],
            [0, 0, 0, 1],
        ],
        dtype="f4",
    )


def tyre(radius, width):
    m = Mesh()
    m.tube("252b30", 0, 0, 0, radius, width, "y", 36)
    for side in (-1, 1):
        for r, w, shade in [
            (0.91, 0.015, "35393d"),
            (0.625, 0.025, TYRE),
            (0.53, 0.039, STEEL),
            (0.41, 0.045, "48525a"),
            (0.29, 0.058, IVORY),
            (0.18, 0.072, STEEL),
        ]:
            m.tube(shade, 0, side * (width / 2 + w * 0.5), 0, radius * r, w, "y", 24)
        for j in range(8):
            a = j * pi / 4
            m.tube(
                DARK,
                0.36 * radius * cos(a),
                side * (width / 2 + 0.048),
                0.36 * radius * sin(a),
                0.015,
                0.012,
                "y",
                6,
            )
    return m


def tractor():
    m = Mesh()
    m.box(NAVY, 1.41, 0, 0.62, 4.53, 1.89, 0.59)
    m.box(GOLD, 0.77, 0, 1.08, 3.03, 2.51, 0.31)
    m.box(GOLD, 2.9, 0, 1.01, 1.54, 2.54, 0.22)
    m.box(BLACK, 2.93, 0, 1.35, 1.52, 2.42, 0.68)
    m.box(PANE, 2.93, 0, 1.43, 1.54, 2.46, 0.49)
    m.box(CHALK, 2.94, 0, 1.715, 1.64, 2.56, 0.105)
    m.box(NAVY, 3.51, 0, 0.64, 0.66, 2.55, 0.69)
    m.box(GOLD, 3.82, 0, 0.72, 0.11, 2.48, 0.4)
    for a in range(5):
        m.box(BLACK, 3.89, 0, 0.58 + a * 0.073, 0.04, 1.07, 0.038)
    for x in (2.2, 2.95, 3.65):
        for s in (-1, 1):
            m.box(NAVY, x, 1.22 * s, 1.42, 0.078, 0.065, 0.55)
    for s in (-1, 1):
        m.box(GOLD, 1.15, s * 1.134, 0.71, 1.23, 0.31, 0.58)
        m.box(IVORY, 1.15, s * 1.304, 0.74, 1.19, 0.024, 0.144)
        m.box(BLACK, 1.14, s * 1.318, 0.57, 1.16, 0.035, 0.099)
        m.box(CHALK, 3.899, s * 0.94, 0.76, 0.044, 0.38, 0.164)
        m.box(ORANGE, 3.901, s * 1.19, 0.76, 0.041, 0.112, 0.156)
        m.box(GOLD, -0.75, s * 1.206, 0.972, 0.45, 0.176, 0.242)
        m.box(RED, -0.983, s * 1.206, 0.976, 0.037, 0.149, 0.093)
        m.tube(STEEL, -0.87, s * 1.21, 0.76, 0.068, 0.35, n=12)
        m.tube(NAVY, 3.39, s * 1.42, 1.445, 0.045, 0.385, n=8)
        m.box(NAVY, 3.49, s * 1.42, 1.536, 0.088, 0.15, 0.23)
        m.box(NAVY, 3.55, s * 1.314, 1.382, 0.11, 0.26, 0.055)
        m.tube(NAVY, 2.36, s * 0.93, 1.808, 0.122, 0.122)
        m.tube(ORANGE, 2.36, s * 0.93, 1.932, 0.091, 0.161)
        for k in range(10):
            m.box(DARK, -0.36 + 0.094 * k, s * 0.86, 1.24, 0.044, 0.55, 0.041)
    m.box(DARK, 0.73, 0, 1.27, 0.42, 0.63, 0.11)
    m.tube(IVORY, 0.73, 0, 1.41, 0.159, 0.23)
    m.tube(NAVY, 0.73, 0, 1.425, 0.162, 0.104)
    return m


def gear():
    m = Mesh()
    m.tube("abb9bf", 0, 0, 1.39, 0.107, 1.82, n=24)
    m.tube(DARK, 0, 0, 0.669, 0.137, 0.238, n=24)
    m.tube(STEEL, 0, 0, 0.36, 0.095, 0.91, "y")
    m.tube(IVORY, 0, 0, 1.91, 0.163, 0.46, n=20)
    m.box(NAVY, 0.098, 0, 1.10, 0.07, 0.51, 0.26)
    m.box("29d855", 0.144, 0, 1.10, 0.026, 0.46, 0.21)
    for y in (-0.425, 0.425):
        m.add(tyre(0.33, 0.258), 0, y, 0.33)
    return m


def arm(sign):
    m = Mesh()
    for i in (-1, 1):
        m.box(GOLD, 0.35 * i, 0, 0.12, 0.1, 0.23, 0.12)
        m.box(NAVY, 0.35 * i, sign * 0.21, 0.108, 0.152, 0.39, 0.12)
    m.box(NAVY, 0, sign * 0.37, 0.25, 0.82, 0.06, 0.4)
    m.box(GOLD, 0, sign * 0.37, 0.391, 0.86, 0.09, 0.151)
    m.tube(STEEL, 0.362, sign * 0.478, 0.241, 0.066, 0.185, "y")
    return m


def worker():
    m = Mesh()
    m.tube(NAVY, 0, 0, 0.89, 0.215, 0.28, n=8)
    m.tube("f05217", 0, 0, 1.16, 0.235, 0.56, n=10, top=0.265)
    for z, r in [(1.013, 0.246), (1.107, 0.251)]:
        m.tube("d7ed78", 0, 0, z, r, 0.048, n=10)
    m.tube("ae7450", 0, 0, 1.568, 0.124, 0.272, n=16)
    m.tube(YELLOW, 0, 0.024, 1.65, 0.167, 0.057, n=16)
    m.tube(YELLOW, 0, 0, 1.73, 0.148, 0.13, n=16, top=0.088)
    m.box(PANE, 0, 0.116, 1.57, 0.25, 0.04, 0.06)
    return m


def closure():
    m = Mesh()
    for i in (-1, 1):
        m.box(DARK, 0, 1.3 * i, 0.132, 3, 0.3, 0.264)
        for j in (-1, 1):
            m.box(STEEL, i * 1.29, j * 1.29, 1.44, 0.08, 0.08, 2.7)
            m.tube(ORANGE, i * 1.29, j * 1.29, 2.884, 0.118, 0.21)
        for z in (0.6, 1.5, 2.4):
            for j in range(7):
                c = CHALK if j % 2 else RED
                m.box(c, (j - 3) * 0.419, i * 1.35, z, 0.419, 0.116, 0.42)
                m.box(c, i * 1.35, (j - 3) * 0.419, z, 0.116, 0.419, 0.42)
    return m


def paint_path(plan, color, height, dashed=False):
    m = Mesh()
    pts = [plan["start"]] + [step[2] for step in plan["steps"]]
    for i, (a, b) in enumerate(itertools.pairwise(pts)):
        if dashed and (i // 10) % 2:
            continue
        m.stripe(NAVY, a, b, 0.55, height)
        m.stripe(color, a, b, 0.33, height + 0.012)
    return m


def vertices(mesh):
    pieces = []
    for col, points in mesh.parts.items():
        if not points:
            continue
        value = np.zeros((len(points), 10), dtype="f4")
        value[:, :6] = np.array(points, dtype="f4")
        value[:, 6:9] = np.array(list(bytes.fromhex(col))) / 255.0
        if col in (GLASS, PANE, "3e6476", "4c7488", "426981"):
            value[:, 9] = 1
        if col in ("b6b5ae", ASPHALT, "676d70", "819061"):
            value[:, 9] = {"b6b5ae": 2, ASPHALT: 3, "676d70": 3, "819061": 4}[col]
        if col in ("52f9d6", "ff7562"):
            value[:, 9] = 5
        pieces.append(value)
    return np.concatenate(pieces)


def scenery(run, detail=None):
    plane = airliner(prepare())
    field = apron_mesh(plane)
    field.stripe("819061", (-400, 0), (400, 0), 800, 0)
    if detail:
        manifest = json.loads((detail / "manifest.json").read_text())["meshes"]["lod0"]
        for name in JET:
            obj = gzip.decompress((detail / f"lod0-{name}.obj.gz").read_bytes())
            if hashlib.sha256(obj).hexdigest() != manifest[name]["sha256"]:
                raise ValueError(f"Invalid aircraft mesh {name}")
        plane = airliner(detail, "lod0")
    # The civil aircraft mesh omits the moving nose gear by design.
    # Low skyline beyond the active movement area. Visual backdrop only.
    rng = np.random.default_rng(308)
    for j in range(180):
        d = rng.uniform(360, 420)
        h = rng.uniform(11, 62)
        x, y = d * cos(j * 0.121), d * sin(j * 0.121)
        field.box(
            ["a7b8c0", "99adb8", "9fa9b6", "b3bbc3"][j % 4], x, y, h / 2, 17, 17, h
        )
    scene = {
        "apron": field,
        "jet": plane,
        "nose": gear(),
        "tug": tractor(),
        "wheel": tyre(R, 0.31),
        "left": arm(1),
        "right": arm(-1),
        "worker": worker(),
        "barrier": closure(),
    }
    deck = Mesh()
    deck.box(GOLD, 0.61, 0, 0.28, 0.12, 2.20, 0.15)
    scene["deck"] = deck
    for kind in ("leg", "sleeve"):
        m = Mesh()
        if kind == "leg":
            m.tube(NAVY, 0, 0, -0.375, 0.099, 0.75, n=10)
            m.box(TYRE, 0, 0.047, -0.765, 0.186, 0.31, 0.13)
            m.tube(STEEL, 0, 0, -0.63, 0.102, 0.052, n=10)
        else:
            m.tube("df521c", 0, 0, -0.236, 0.084, 0.45, n=10)
            m.tube(DARK, 0, 0, -0.48, 0.079, 0.126, n=10)
        scene[kind] = m
    for i, plan in enumerate(run["plans"]):
        scene[f"plan{i}"] = paint_path(
            plan, ("ff7562", "52f9d6")[i], 0.066 + 0.025 * i, not i
        )
    return {name: vertices(m) for name, m in scene.items()}


def read_mission(folder):
    request = json.loads((folder / "request.json").read_text())
    run = read_run(folder)
    if (
        request.get("apron") != "A12"
        or run["result"] != "COMPLETE"
        or request["obstacles"] != run["obstacles"]
        or request["closure"] != ["road", -58, 10, 3, 3]
        or not run["crossing"]
        or request["goal"] != {"x": -95, "y": -35, "yaw": pi / 4}
    ):
        raise ValueError("Expected the verified A12 crossing and closure scenario")
    verify(run, Stand(**request["goal"]))
    return run


def sample(frames, t):
    v = np.clip((t - 0.5) * 5, 0, len(frames) - 1)
    i = int(v)
    a, b = frames[i], frames[min(i + 1, len(frames) - 1)]
    w = v - i

    def lerp(x, y):
        return tuple(l + (r - l) * w for l, r in zip(x, y))

    f = {k: lerp(a[k], b[k]) for k in ("state", "person", "slides", "wheels")}
    f["bodies"] = {k: lerp(a["bodies"][k], b["bodies"][k]) for k in a["bodies"]}
    f.update({k: a[k] for k in ("phase", "wall", "load", "angle", "speed", "height")})
    f["t"] = t
    f["hold"] = a.get("hold", False)
    f["replan"] = a.get("replan", False)
    return f


def transforms(f, run, paths=False):
    yield "apron", pose()
    tug, jet, nose = (pose(*f["bodies"][k]) for k in ("tractor", "jet", "bogie"))
    yield "jet", jet
    yield "tug", tug
    yield "nose", nose
    deck = tug @ pose(-OFFSET, 0, f["slides"][2])
    yield "deck", deck
    for index, s in enumerate((1, -1)):
        yield (
            ("left" if s == 1 else "right"),
            deck @ pose(0, s * (0.98 - f["slides"][index])),
        )
        spin = f["wheels"][2 + index]
        for x in (0, BASE):
            yaw = f["wheels"][index] if x else 0
            yield "wheel", tug @ pose(x, s * TRACK / 2, R, pitch=spin, yaw=yaw)
    x, y = f["person"]
    gait = sin((y + 18) * 3.7) if -18 < y < 55 else 0
    yield "worker", pose(x, y)
    for s in (-1, 1):
        yield "leg", pose(x + s * 0.126, y, 0.83, s * 0.40 * gait)
        yield "sleeve", pose(x + s * 0.292, y, 1.385, -s * 0.38 * gait)
    if f["wall"]:
        yield "barrier", pose(*f["wall"])
    for i, plan in enumerate(run["plans"]):
        if paths and f["t"] >= plan["t"]:
            yield f"plan{i}", pose()


def focus(f, kind):
    p = f["state"]
    if kind == "plane":
        return np.array([p[6] - 14 * cos(p[8]), p[7] - 14 * sin(p[8]), 3.5])
    if kind == "coupling":
        return np.array([p[6], p[7], 0.62])
    if kind == "tug":
        return np.array([p[0] + cos(p[2]), p[1] + sin(p[2]), 1.72])
    if kind == "tail":
        return np.array([p[6] - 34 * cos(p[8]), p[7] - 34 * sin(p[8]), 2.6])
    if kind == "walk":
        return np.array([-44.5, f["person"][1] * 0.66, 1.6])
    if kind == "plan":
        return np.array([-52.0, -13.0, 0.0])
    if kind == "wing":
        return np.array([-50.0, 5.8, 1.0])
    if kind == "departure":
        return np.array([p[6] + 2, p[7] + 2, 1.1])
    raise KeyError(kind)


def orbit(center, az, el, dist):
    a, b = az * pi / 180, el * pi / 180
    return center + dist * np.array([cos(a) * cos(b), sin(a) * cos(b), sin(b)])


# Simulation stop time, movie segment duration, focus, camera orbits and vertical FOV.
SHOTS = [
    (7.8, 4.4, "plane", (-135, 19, 63), (-104, 12, 50), 36),
    (12.7, 3.0, "tug", (-47, 14, 14), (-60, 11, 12.3), 35),
    (17.0, 3.0, "coupling", (-143, 15, 4.68), (-126, 13, 4.13), 32),
    (26.0, 3.6, "coupling", (-88, 6, 3.78), (-105, 6, 4.35), 34),
    (40.0, 4.1, "walk", (-128, 19, 23.5), (-158, 16, 19.8), 35),
    (53.5, 3.0, "tail", (145, 21, 39), (162, 29, 46), 37),
    (66.0, 4.7, "plan", (-88, 69, 118), (-83, 77, 111), 40),
    (83.0, 3.2, "tug", (-49, 12, 16), (-82, 9, 16.5), 36),
    (102.0, 4.5, "plane", (-111, 18, 48), (-130, 23, 51), 35),
    (121.0, 5.0, "wing", (84, 57, 46), (114, 62, 50), 40),
    (151.0, 4.6, "plane", (-74, 17, 51), (-41, 15, 46), 36),
    (168.4, 3.9, "plane", (102, 28, 54), (116, 25, 48), 38),
    (187.5, 3.8, "coupling", (-88, 7, 4.65), (-65, 7, 4.55), 36),
    (192.0, 2.6, "coupling", (-73, 12, 5.4), (-52, 17, 6.55), 34),
    (203.3, 4.7, "departure", (-38, 11, 16), (-24, 18, 26), 36),
]


def movie_time(t):
    start = 0.5
    for index, (end, duration, *_) in enumerate(SHOTS):
        if t <= duration:
            return index, start + (end - start) * t / duration
        start = end
        t -= duration
    return len(SHOTS) - 1, SHOTS[-1][0]


def camera(f, index):
    end, _, kind, a, b, angle = SHOTS[index]
    start = SHOTS[index - 1][0] if index else 0.5
    mix = (f["t"] - start) / (end - start)
    center = focus(f, kind)
    eye = orbit(center, *(x + (y - x) * mix for x, y in zip(a, b)))
    return eye, center, angle

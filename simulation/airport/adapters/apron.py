"""A fictional contact stand. Geometry is shared by Gazebo and the offline viewer.

Coordinates are in metres. The apron faces east. Thin markings and architectural
detail are visual, while the fixed occupancy rectangles are both DART collision
objects and planning obstacles. The aircraft's existing physics is unchanged.
"""

import gzip
import itertools
from collections import defaultdict
from math import cos, hypot, pi, sin
from pathlib import Path

from .world import pose

IVORY = "e5e9eb"
CHALK = "f9f7ee"
STEEL = "98a8ae"
GLASS = "345a70"
DARK = "223440"
BLACK = "22282c"
ASPHALT = "575e62"
YELLOW = "ffbd16"
RED = "dc4436"
BLUE = "126599"
ORANGE = "ed7725"
PANE = "172b37"
TYRE = "26282a"
SKY = "81afc7"
LEVEL = 0.012
JET = {
    "paint_white": "f5f6f5",
    "paint_wing": "c3cdd6",
    "cabin_window": PANE,
    "paint_belly": "b7c3c8",
    "paint_stripe": BLUE,
    "dark_duct": BLACK,
    "cockpit_glass": PANE,
    "panel_gap": STEEL,
    "exhaust_metal": "676e78",
    "nav_red": RED,
    "beacon_red": RED,
    "nav_green": "319875",
    "tire": TYRE,
    "strobe_white": CHALK,
    "wheel_hub": STEEL,
    "gear_paint": IVORY,
    "well_primer": "978866",
    "oleo_chrome": STEEL,
    "bare_metal": "8d9fae",
}
PARKED = [(-4, 54, "0b86a3"), (-4, -54, RED), (-4, 108, "eeab28"), (-4, -108, BLUE)]
# Each kerbside service zone is represented by a conservative occupied box.
FIXED = [
    ("terminal", 61, 0, 45, 303, 18),
    ("tower", 16, 154, 14, 14, 48),
    ("hangar", -104, 139, 110, 34, 21),
    ("depot", -206, -50, 42, 186, 13),
    ("apron_bus", 24, -17, 3.1, 12.4, 3.2),
    ("catering", -8, 25, 9.5, 3.6, 4.3),
    ("dollies", -14, -26, 16, 3.7, 2.6),
    ("ramp", 12, 14, 8, 3.5, 3.6),
    ("stand_steps", -79, -64, 9, 4, 4.6),
    ("gse", -72, 42, 13, 5, 3.8),
]
for i, (x, y, _) in enumerate(PARKED):
    FIXED.append((f"parked_{i}", x - 14, y, 39, 36, 12))
    FIXED.append((f"bridge_{i}", 21, y + 4, 38, 13, 8))
FIXED.append(("bridge_12", 29, 9, 22, 7, 8))
for i, y in enumerate([-81, -28, 28, 81]):
    FIXED.append((f"light_{i}", 14, y, 1.6, 1.6, 23))


def obstacles():
    return [row[:5] for row in FIXED]


def rgba(color):
    return " ".join(f"{c / 255:.5f}" for c in bytes.fromhex(color)) + " 1"


def shifted(p, dx, dy, yaw=0, dz=0):
    x, y, z = p
    return dx + x * cos(yaw) - y * sin(yaw), dy + y * cos(yaw) + x * sin(yaw), z + dz


class Mesh:
    """Flattened triangles, each vertex is (xyz, normal). Lengths in metres."""

    def __init__(self):
        self.parts = defaultdict(list)

    def quad(self, color, a, b, c, d):
        u, v = [j - i for i, j in zip(a, b)], [j - i for i, j in zip(a, c)]
        n = (
            u[1] * v[2] - u[2] * v[1],
            u[2] * v[0] - u[0] * v[2],
            u[0] * v[1] - u[1] * v[0],
        )
        size = hypot(*n)
        if size <= 1e-9:
            return
        normal = tuple(x / size for x in n)
        points = (a, b, c) if c == d else (a, b, c, a, c, d)
        self.parts[color].extend((*p, *normal) for p in points)

    def box(self, color, x, y, z, length, width, height, yaw=0):
        u, v = length / 2, width / 2
        corners = [
            shifted((a, b, z + h), x, y, yaw)
            for h in (-height / 2, height / 2)
            for a, b in ((-u, -v), (u, -v), (u, v), (-u, v))
        ]
        for face in (
            (0, 3, 2, 1),
            (4, 5, 6, 7),
            (0, 1, 5, 4),
            (1, 2, 6, 5),
            (2, 3, 7, 6),
            (3, 0, 4, 7),
        ):
            self.quad(color, *(corners[i] for i in face))

    def tube(self, color, x, y, z, r, length, axis="z", n=16, top=None):
        def vertex(i, radius, h):
            a = i * 2 * pi / n
            u, v = radius * cos(a), radius * sin(a)
            return (x + u, y + v, z + h) if axis == "z" else (x + u, y - h, z + v)

        r2 = r if top is None else top
        for i in range(n):
            a, b = (vertex(j, r, -length / 2) for j in (i, i + 1))
            c, d = (vertex(j, r2, length / 2) for j in (i + 1, i))
            self.quad(color, a, b, c, d)
            self.quad(color, d, c, vertex(i, 0, length / 2), vertex(i, 0, length / 2))
            self.quad(color, b, a, vertex(i, 0, -length / 2), vertex(i, 0, -length / 2))

    def stripe(self, color, a, b, width, z=LEVEL):
        dx, dy = b[0] - a[0], b[1] - a[1]
        w = width / (2 * hypot(dx, dy))
        self.quad(
            color,
            (a[0] + dy * w, a[1] - dx * w, z),
            (b[0] + dy * w, b[1] - dx * w, z),
            (b[0] - dy * w, b[1] + dx * w, z),
            (a[0] - dy * w, a[1] + dx * w, z),
        )

    def add(self, mesh, x, y, z=0, yaw=0, palette=None):
        for color, rows in mesh.parts.items():
            target = self.parts[(palette or {}).get(color, color)]
            target.extend(
                (*shifted(row[:3], x, y, yaw, z), *shifted(row[3:], 0, 0, yaw))
                for row in rows
            )

    def visuals(self, folder, name):
        """One OBJ per material. SDF relative paths keep the world relocatable."""
        base = Path(folder)
        parts = []
        for color, vertices in sorted(self.parts.items()):
            if not vertices:
                continue
            key = f"{name}-{color}"
            dest = base / (key + ".obj")
            with dest.open("w") as f:
                for x, y, z, i, j, k in vertices:
                    f.write(f"v {x:.5f} {y:.5f} {z:.5f}\nvn {i:.5f} {j:.5f} {k:.5f}\n")
                for i in range(1, len(vertices) + 1, 3):
                    f.write(f"f {i}//{i} {i + 1}//{i + 1} {i + 2}//{i + 2}\n")
            mat = rgba(color)
            parts.append(
                f'<visual name="{key}"><geometry><mesh><uri>{dest.name}</uri></mesh></geometry>'
                f"<material><ambient>{mat}</ambient><diffuse>{mat}</diffuse></material></visual>"
            )
        return "".join(parts)


def airliner(data, level="lod2"):
    """Use the project's verified, nose-gear-free CC0 twin jet."""
    plane = Mesh()
    for key, color in JET.items():
        vs, ns = [], []
        with gzip.open(data / f"{level}-{key}.obj.gz", "rt") as f:
            for line in f:
                kind, *fields = line.split()
                if kind in ("v", "vn"):
                    x, y, z = map(float, fields)
                    (vs if kind == "v" else ns).append(
                        ((5 if kind == "v" else 0) - x, -y, z)
                    )
                elif kind == "f":
                    for field in fields:
                        i, _, j = field.split("/")
                        plane.parts[color].append((*vs[int(i) - 1], *ns[int(j) - 1]))
    return plane


# Stroke lettering for apron lead-in boards. Glyph height is one unit.
GLYPHS = {
    "A": [[(0, 0), (0.28, 1), (0.56, 0)], [(0.12, 0.37), (0.44, 0.37)]],
    "0": [[(0, 0), (0, 1), (0.52, 1), (0.52, 0), (0, 0)]],
    "1": [[(0.02, 0.76), (0.27, 1), (0.27, 0)], [(0.02, 0), (0.52, 0)]],
    "2": [
        [
            (0, 0.9),
            (0.1, 1),
            (0.43, 1),
            (0.53, 0.9),
            (0.53, 0.64),
            (0, 0.06),
            (0, 0),
            (0.53, 0),
        ]
    ],
    "3": [[(0, 1), (0.52, 1), (0.52, 0), (0, 0)], [(0.52, 0.5), (0.07, 0.5)]],
    "4": [[(0.45, 0), (0.45, 1), (0, 0.31), (0.56, 0.31)]],
    "5": [[(0.52, 1), (0, 1), (0, 0.52), (0.52, 0.52), (0.52, 0), (0, 0)]],
    "B": [
        [
            (0, 0),
            (0, 1),
            (0.42, 1),
            (0.54, 0.85),
            (0.54, 0.62),
            (0.4, 0.5),
            (0.54, 0.37),
            (0.54, 0.15),
            (0.42, 0),
            (0, 0),
        ],
        [(0, 0.5), (0.4, 0.5)],
    ],
}


def letters(mesh, label, x, y, z, size, color, upright=False, angle=0):
    for index, letter in enumerate(label):
        for stroke in GLYPHS[letter]:
            points = [
                ((u + 0.8 * index - 0.4 * len(label) + 0.12) * size, (v - 0.5) * size)
                for u, v in stroke
            ]
            for a, b in itertools.pairwise(points):
                if upright:
                    # Read from the taxiway looking towards +X.
                    du, dv = b[0] - a[0], b[1] - a[1]
                    w = 0.06 * size / hypot(du, dv)
                    q = [
                        (x, y - p[0] - dv * r, z + p[1] - du * r)
                        for p, r in [(a, w), (b, w), (b, -w), (a, -w)]
                    ]
                    mesh.quad(color, *q)
                else:
                    mesh.stripe(
                        color,
                        shifted((*a, 0), x, y, angle),
                        shifted((*b, 0), x, y, angle),
                        0.112 * size,
                        z,
                    )


def bridge(m, x, y):
    # Retracted at A12. Neighbour gates use a longer telescoping section.
    a = (38 + x) / 2
    m.box(STEEL, a, y, 5.45, 38 - x, 3.75, 3.75)
    m.box(IVORY, a, y, 7.4, 38.3 - x, 4.05, 0.30)
    m.box(DARK, a, y, 3.55, 38 - x, 3.84, 0.24)
    for s in (-1, 1):
        m.box(GLASS, a, y + s * 1.895, 5.6, 37 - x, 0.08, 2.05)
        for i in range(x + 1, 38, 3):
            m.box(IVORY, i, y + s * 1.96, 5.55, 0.17, 0.12, 2.25)
    m.tube(IVORY, x, y, 5.6, 2.05, 3.9)
    m.tube(DARK, x, y, 5.5, 2.1, 1.65)
    m.box(STEEL, x + 2, y, 1.9, 1.7, 2.7, 3.8)
    for s in (-1, 1):
        m.tube(TYRE, x + 2, y + s * 1.29, 0.49, 0.49, 0.38, "y")


def terminal(m):
    m.box("71808a", 61, 0, 7.85, 44, 302, 15.7)
    m.box("e2e1db", 60, 0, 16.3, 50, 306, 1.3)
    m.box(DARK, 35, 0, 15.7, 0.2, 306, 0.35)
    for i in range(-50, 51):
        y = 3 * i
        c = [GLASS, "3e6476", "4c7488", "4c7488", "426981"][(i * 13) % 5]
        m.box(c, 38.8, y, 10.3, 0.45, 2.97, 9.9)
        m.box(STEEL, 38.38, y - 1.455, 10.3, 0.42, 0.10, 10.25)
        if not i % 3:
            m.box(IVORY, 38.1, y, 7.75, 0.98, 0.85, 15.5)
            m.box(DARK, 38.1, y, 1.1, 1.05, 0.98, 2.2)
            m.box(STEEL, 58, y, 17.25, 45, 0.32, 0.61)
        if not i % 6:
            m.box(PANE, 38.92, y + 3.2, 2.06, 0.38, 5.22, 4.12)
    for z in (5.1, 7.55, 10.3, 13.05):
        m.box(
            IVORY if z == 5.1 else STEEL,
            38.3,
            0,
            z,
            0.42,
            302,
            0.4 if z == 5.1 else 0.13,
        )
    for j in range(-2, 3):
        y = j * 54
        m.box(BLACK, 37.53, y, 11.35, 0.5, 7.85, 4.24)
        m.box(YELLOW, 37.24, y, 11.35, 0.11, 7.5, 3.85)
        letters(m, "A" + str(12 + j), 37.16, y, 11.35, 2.42, BLACK, True)
        bridge(m, 21 if j == 0 else 5, y + (9 if j == 0 else 5))
    # ATC tower, octagonal glazed cab, roof antenna and day marks.
    x, y = 16, 154
    for z, r, h, col, top in [
        (18, 3.2, 36, IVORY, 2.5),
        (37, 2.8, 3, DARK, 6),
        (39, 6.6, 1, IVORY, 6.6),
        (41, 5.4, 3, GLASS, 6.6),
        (42.92, 6.85, 0.86, DARK, 6.85),
        (43.6, 5, 0.54, IVORY, 4.2),
    ]:
        m.tube(col, x, y, z, r, h, n=12, top=top)
    for i in range(12):
        ang = pi * i / 6
        m.box(STEEL, x + 5.91 * cos(ang), y + 5.91 * sin(ang), 41, 0.17, 0.17, 3.2)
    for i in range(5):
        m.tube(RED if i % 2 else CHALK, x, y, 44.2 + i * 0.78, 0.13, 0.8, n=8)
    for x, y, l, w, h in [(-104, 139, 110, 34, 21), (-206, -50, 42, 186, 13)]:
        m.box("a4b1b6", x, y, h / 2, l, w, h)
        m.box(IVORY, x, y, h + 0.24, l + 1, w + 1, 0.48)
        for side in (-1, 1):
            m.box(BLUE, x, y + w * 0.5 * side, h - 2, l, 0.28, 1.3)
        if x == -104:
            for a in (-34, 0, 34):
                m.box("536774", x + a, 121.95, 8, 31, 0.35, 16)
                m.box(DARK, x + a, 121.72, 13, 31, 0.25, 1.75)
        else:
            for a in range(-84, 90, 12):
                m.box(GLASS, x + l / 2, y + a, 6, 0.25, 9, 9)
    for _, x, y, _, _, _ in [r for r in FIXED if r[0].startswith("light_")]:
        m.tube(STEEL, x, y, 11, 0.28, 22, top=0.11, n=8)
        m.box(DARK, x, y, 21, 0.6, 4.4, 0.42)
        for i in range(-2, 3):
            m.box(STEEL, x - 0.33, y + i * 0.88, 21.5, 0.68, 0.84, 1.08)
            m.box("ffffea", x - 0.69, y + i * 0.88, 21.5, 0.09, 0.78, 1)


def vehicle(bus=False, steps=False):
    m = Mesh()
    l = 11.7 if bus else 7.8
    m.box(BLACK, 0, 0, 0.63, l, 2.45, 0.52)
    m.box(IVORY, 0, 0, 1, l, 2.55, 0.59)
    m.box(GLASS, l / 2 - 0.98, 0, 1.85, 1.85, 2.52, 1.16)
    m.box(CHALK, l / 2 - 0.98, 0, 2.51, 2.1, 2.62, 0.17)
    for s in (-1, 1):
        for a in (-0.34, 0.34):
            m.tube(TYRE, a * l, s * 1.23, 0.46, 0.46, 0.29, "y", 10)
            m.tube(STEEL, a * l, s * 1.4, 0.46, 0.255, 0.06, "y", 10)
        m.box(CHALK, l / 2, s * 0.94, 0.92, 0.06, 0.48, 0.24)
        m.box(RED, -l / 2, s * 0.94, 0.96, 0.065, 0.43, 0.29)
    m.box(ORANGE, l / 2 - 1.4, 0, 2.69, 0.35, 0.9, 0.18)
    if bus:
        m.box(GLASS, -0.95, 0, 1.98, l - 1.94, 2.5, 1.4)
        m.box(IVORY, 0, 0, 2.75, l, 2.6, 0.2)
        m.box(BLUE, 0, 0, 1.06, l, 2.62, 0.36)
        for t in range(-5, 6):
            m.box(DARK, t, 0, 1.93, 0.095, 2.57, 1.32)
    elif steps:
        for i in range(12):
            h = i * 0.235 + 1.2
            m.box(IVORY, 1.15 - i * 0.43, 0, h, 0.46, 2.1, 0.23)
            for s in (-1, 1):
                m.box(YELLOW, 1.15 - i * 0.43, s * 1.04, h + 0.45, 0.46, 0.09, 0.95)
    else:
        m.box(IVORY, -1.08, 0, 2.64, l - 2.35, 2.7, 2.98)
        m.box(BLUE, -1.08, 0, 2.22, l - 2.32, 2.75, 0.5)
        m.box(DARK, -1.08, 0, 3.35, l - 3.3, 2.76, 0.25)
    return m


def ground(m):
    # Surface appearance, no duplicate physical pavement or raised kerbs.
    m.stripe("b6b5ae", (-173, 0), (38.8, 0), 298, 0.003)
    m.stripe(ASPHALT, (-91, -240), (-91, 250), 44, 0.005)
    m.stripe(ASPHALT, (-331, -380), (-331, 380), 54, 0.005)
    for x in (-111, -71, -349, -313):
        m.stripe(CHALK, (x, -240), (x, 240), 0.19, 0.009)
    for i in range(-11, 12):
        m.stripe(CHALK, (-331, 30 * i), (-331, 30 * i + 16), 0.76)
    # Service lane parallel to the terminal face.
    m.stripe("676d70", (25, -150), (25, 150), 9, 0.006)
    for x in (20.85, 29.15):
        m.stripe(CHALK, (x, -150), (x, 150), 0.17)
    for i in range(-24, 25):
        m.stripe(CHALK, (25, i * 6), (25, i * 6 + 3), 0.18)
    for y in (-108, -54, 0, 54, 108):
        for side in (-1, 1):
            m.stripe(RED, (-38, y + side * 21), (18, y + side * 21), 0.21)
            m.stripe(CHALK, (-38, y + side * 21.26), (18, y + side * 21.26), 0.17)
            m.stripe(RED, (18, y + side * 21), (18, y + side * 5), 0.21)
            m.stripe(RED, (-38, y + side * 21), (-42, y + side * 14), 0.22)
        m.stripe(BLACK, (-67, y), (16, y), 0.46, 0.015)
        m.stripe(YELLOW, (-67, y), (16, y), 0.235, 0.019)
        for lane in (-1, 1):
            # Curves terminate tangent to taxiway Alpha.
            last = (-67, y)
            for j in range(1, 25):
                a = j * pi / 48
                now = (-67 - 24 * sin(a), y + lane * 24 * (1 - cos(a)))
                m.stripe(BLACK, last, now, 0.45, 0.015)
                m.stripe(YELLOW, last, now, 0.23, 0.019)
                last = now
        for t in (0, 2.3, 4.6):
            m.stripe(YELLOW, (t, y - 1.75), (t, y + 1.75), 0.24, 0.021)
        m.stripe(BLACK, (7, y), (12, y), 9, 0.024)
        m.stripe(YELLOW, (7.2, y), (11.8, y), 8.6, 0.027)
        letters(m, "A" + str(12 + y // 54), 9.5, y, 0.033, 3, BLACK, angle=-pi / 2)
    m.stripe(YELLOW, (-91, -236), (-91, 250), 0.26, 0.021)
    for i in range(-24, 26):
        m.tube("adeabd", -91, i * 10, 0.027, 0.09, 0.022, n=8)
    # Mark the remote handover point with a centreline and nose stop bar.
    a = pi / 4

    def at(x, y):
        return shifted((x, y, 0), -95, -35, a)[:2]

    for y in (-18.8, 18.8):
        m.stripe(RED, at(-36, y), at(7, y), 0.18, 0.029)
    m.stripe(BLACK, at(-52, 0), at(15, 0), 0.53, 0.031)
    m.stripe(YELLOW, at(-52, 0), at(15, 0), 0.27, 0.034)
    m.stripe(YELLOW, at(0, -3), at(0, 3), 0.3, 0.037)
    m.stripe(YELLOW, at(6, 0), at(10, 0), 8.8, 0.039)
    letters(m, "B15", *at(8, 0), 0.042, 2.75, BLACK, angle=-pi / 4)
    for y in range(-22, 25, 2):
        m.stripe(CHALK, (-50.6, y), (-47.4, y), 0.75, 0.027)
    for x in (-51, -47):
        m.stripe(CHALK, (x, -22), (x, 25), 0.11, 0.029)


def apron_mesh(plane):
    scene = Mesh()
    ground(scene)
    terminal(scene)
    for x, y, dye in PARKED:
        scene.add(plane, x, y, palette={BLUE: dye})
        scene.tube(STEEL, x, y, 1.14, 0.13, 1.75, n=8)
        scene.tube(TYRE, x, y, 0.35, 0.35, 1.05, "y", 10)
    scene.add(vehicle(True), 24, -17, yaw=pi / 2)
    scene.add(vehicle(), -8, 25)
    scene.add(vehicle(), -72, 42, yaw=pi)
    scene.add(vehicle(steps=True), -79, -64)
    for x, y in [(-19, -26), (-15, -26), (-11, -26), (-7, -26), (10.3, 14), (14, 14)]:
        scene.box(STEEL, x, y, 0.56, 3.63, 1.95, 0.34)
        scene.box("bfd0d4", x, y, 1.37, 3.17, 1.82, 1.32)
        scene.box(DARK, x, y, 1.46, 2.51, 1.86, 0.94)
        for s in (-1, 1):
            scene.tube(TYRE, x + s * 1.2, y, 0.27, 0.27, 1.95, "y", 8)
    return scene


def airfield(out, data, jet, pavement):
    """Swap only the jet hull visuals. Keep its collisions, joints and contact sensors."""
    from xml.etree import ElementTree as ET

    plane = airliner(data)
    root = ET.fromstring(jet)
    link = root.find("./link[@name='jet']")
    for visual in link.findall("visual"):
        link.remove(visual)
    for visual in ET.fromstring("<parts>" + plane.visuals(out, "jet") + "</parts>"):
        link.append(visual)
    jet = ET.tostring(root, encoding="unicode")
    pavement += apron_mesh(plane).visuals(out, "field")
    for name, x, y, l, w, h in FIXED:
        pavement += f'<collision name="{name}_c">{pose(x, y, h / 2)}<geometry><box><size>{l} {w} {h}</size></box></geometry></collision>'
    # External observer has no connection to the decision logic.
    pavement += """<sensor name="overlook" type="camera"><pose>-46 -39 14 0 0.219 0.811</pose>
        <topic>/stand/overview</topic><always_on>true</always_on><update_rate>1</update_rate>
        <camera><horizontal_fov>1.22</horizontal_fov><image><width>960</width><height>540</height>
        <format>R8G8B8</format></image><clip><near>.2</near><far>450</far></clip></camera></sensor>"""
    return jet, pavement

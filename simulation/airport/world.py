"""Harmonic fixture. +x runs along runway 09. Origin is the tug rear axle."""

from pathlib import Path
from math import pi
import gzip
import xml.etree.ElementTree as ET

BASE, TRACK, R, OFFSET, BAR, MAIN = 2.36, 1.72, 0.445, 1.44, 5.0, 13.6
STEP = 0.005
WHITE, AMBER, DARK = ".85 .9 .95", "1 .64 .02", ".09 .13 .16"


def pose(x=0, y=0, z=0, yaw=0):
    return f"<pose>{x} {y} {z} 0 0 {yaw}</pose>"


def block(name, x, y, z, l, w, h, color, physical=True):
    body = pose(x, y, z) + f"<geometry><box><size>{l} {w} {h}</size></box></geometry>"
    c = f'<collision name="{name}_c">{body}</collision>' if physical else ""
    return (
        c
        + f'<visual name="{name}">{body}<material><ambient>{color} 1</ambient><diffuse>{color} 1</diffuse></material></visual>'
    )


def mass(m, x, z, l, w, h):
    xx, yy, zz = (m * (a * a + b * b) / 12 for a, b in [(h, w), (h, l), (l, w)])
    return f"<inertial>{pose(x,0,z)}<mass>{m}</mass><inertia><ixx>{xx}</ixx><iyy>{yy}</iyy><izz>{zz}</izz></inertia></inertial>"


def axle(name, parent, child, axis="0 0 1", pivot="", limit=1.45):
    limits = (
        f"<limit><lower>{-limit}</lower><upper>{limit}</upper><effort>1000000</effort></limit>"
        if limit
        else ""
    )
    sensor = (
        """<sensor name="nose_load" type="force_torque"><topic>/airport/load</topic>
    <always_on>true</always_on><update_rate>200</update_rate>
    <force_torque><frame>child</frame><measure_direction>parent_to_child</measure_direction></force_torque>
    </sensor>"""
        if name == "nose"
        else ""
    )
    return f"""<joint name="{name}" type="revolute">{pivot}<parent>{parent}</parent><child>{child}</child>
    <axis><xyz>{axis}</xyz>{limits}<dynamics><damping>0.8</damping></dynamics></axis>{sensor}</joint>"""


def meshes(data, out, prefix, dx):
    layers = []
    for source in sorted(data.glob(prefix + "*.obj.gz")):
        name = source.stem
        dest = out / name
        dest.write_bytes(gzip.decompress(source.read_bytes()))
        color = AMBER if prefix == "tug-low-" else WHITE
        for part, c in [
            ("glass", DARK),
            ("window", DARK),
            ("mirror", DARK),
            ("tyre", DARK),
            ("tire", DARK),
            ("red", "1 .05 .04"),
            ("stripe", ".02 .35 .65"),
            ("duct", DARK),
            ("wing", ".55 .64 .7"),
            ("rim", ".65 .72 .8"),
            ("green", "0 1 .4"),
            ("lamp", WHITE),
        ]:
            if part in name:
                color = c
        layers.append(
            f"""<visual name="{name}">{pose(dx,0,0,pi)}
        <geometry><mesh><uri>{dest.name}</uri></mesh></geometry>
        <material><ambient>{color} 1</ambient><diffuse>{color} 1</diffuse></material></visual>"""
        )
    if not layers:
        raise FileNotFoundError(prefix)
    return "".join(layers)


def convoy(data, out):
    body = meshes(data, out, "tug-low-", -OFFSET)
    plane = meshes(data, out, "lod2-", BAR)
    parts = [f"""<model name="tow">{pose(0,0,.002)}
      <link name="tug">{mass(13000,1.1,.84,5,2.6,1.7)}{body}
        <collision name="cab">{pose(1.14,0,1.22)}<geometry><box><size>4.92 2.68 2.0</size></box></geometry></collision>
      </link>
      <link name="bar">{pose(-OFFSET)}
        {mass(200,-2.5,.33,5,.25,.2)}
        {block('beam',-2.5,0,.33,5,.14,.14,AMBER)}
        {block('strut',-5,0,1.3,.2,.2,1.94,DARK)}
      </link>
      {axle('hitch','tug','bar',pivot=pose(0,0,.33))}
      <link name="jet">{pose(-OFFSET-BAR)}
        {mass(50000,-12,3.4,32,16,5)}{plane}
        <collision name="hull">{pose(-14,0,4)}<geometry><box><size>38.5 4.1 4.2</size></box></geometry></collision>
        <collision name="wings">{pose(-13.7,0,3)}<geometry><box><size>10.5 35.4 1</size></box></geometry></collision>
      </link>
      {axle('nose','bar','jet',pivot=pose(0,0,.33))}"""]
    for side, sign in [("l", 1), ("r", -1)]:
        knuckle = "steer_" + side
        parts.append(
            f'<link name="{knuckle}">{pose(BASE,sign*TRACK/2,R)}{mass(40,0,0,.2,.2,.2)}</link>'
        )
        parts.append(axle(knuckle + "_joint", "tug", knuckle, limit=0.55))
        for id_, parent, x, y, r, w in [
            ("front", knuckle, BASE, TRACK / 2, R, 0.31),
            ("rear", "tug", 0, TRACK / 2, R, 0.31),
            ("dual", "bar", -OFFSET - BAR, 0.425, 0.33, 0.22),
            ("main", "jet", -OFFSET - BAR - MAIN, 3.9, 0.60, 0.64),
        ]:
            name = id_ + "_" + side
            cyl = f"<pose>0 0 0 {pi/2} 0 0</pose><geometry><cylinder><radius>{r}</radius><length>{w}</length></cylinder></geometry>"
            vis = (
                f'<visual name="tyre">{cyl}<material><diffuse>{DARK} 1</diffuse></material></visual>'
                if id_ == "dual"
                else ""
            )
            parts.append(
                f'<link name="{name}">{pose(x,sign*y,r)}{mass(110,0,0,r*2,w,r*2)}{vis}<collision name="wheel">{cyl}</collision></link>'
            )
            parts.append(axle(name + "_spin", parent, name, "0 1 0", limit=None))
    return "".join(parts) + "</model>"


def world(data, out, obstacles=(), person=(110, -30)):
    out.mkdir(exist_ok=True, parents=True)
    scenery = block("ground", 70, 0, -0.15, 300, 184, 0.3, ".24 .29 .32")

    def paint(name, x, y, l, w, color=WHITE):
        return block(name, x, y, 0.009, l, w, 0.006, color, False)

    scenery += block("runway", -24, 0, 0.002, 110, 44, 0.004, DARK, False)
    for i in range(-7, 3):
        scenery += paint(f"center{i}", 10 * i, 0, 5, 0.36)
    for sign in (-1, 1):
        scenery += paint(f"edge{sign}", -24, 21 * sign, 110, 0.25)
        for j in range(5):
            scenery += paint(f"threshold{sign}_{j}", -57, sign * (3 + j * 3), 14, 1.35)
        y = sign * 32
        scenery += paint(f"lead{sign}", 115, y, 96, 0.26, AMBER)
        scenery += paint(f"stop{sign}", 153.56, y, 0.26, 6, AMBER)
        for j in [-1, 1]:
            scenery += paint(f"bay{sign}_{j}", 142, y + j * 19, 54, 0.21, "1 .25 .14")
        for j in range(-5, 6):
            scenery += paint(f"cross{sign}_{j}", 116, y + j * 1.45, 4, 0.58)
    for name, x, y, l, w in obstacles:
        building = name in ("terminal", "hangar")
        height = 12 if building else 3
        color = (
            ".38 .54 .65"
            if building
            else AMBER if name in ("stairs", "belt", "closed") else WHITE
        )
        scenery += block(name, x, y, height / 2, l, w, height, color)
        if building:
            for j in range(3):
                scenery += block(
                    f"glass_{name}{j}",
                    x - l / 2 - 0.01,
                    y,
                    2 + 3.5 * j,
                    0.02,
                    w - 0.5,
                    2,
                    ".07 .19 .29",
                    False,
                )
        else:
            scenery += block(
                "stripe_" + name,
                x,
                y,
                2.1,
                l + 0.02,
                w + 0.02,
                0.62,
                ".07 .21 .31",
                False,
            )
            scenery += block(
                "beacon_" + name, x, y, 3.1, 0.45, 0.45, 0.2, "1 .17 .02", False
            )
    person_model = f"""<model name="walker"><static>true</static>{pose(*person)}
    <link name="worker">{block('vest',0,0,1.14,.42,.52,.65,'1 .35 .02')}
    {block('helmet',0,0,1.62,.28,.28,.31,AMBER)}
    {block('legs',0,0,.4,.29,.38,.8,DARK)}</link></model>"""
    file = out / "airport.sdf"
    xml = f"""<sdf version="1.10"><world name="airport">
    <physics name="fixed" type="ignored"><max_step_size>{STEP}</max_step_size><real_time_factor>0</real_time_factor></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-forcetorque-system" name="gz::sim::systems::ForceTorque"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <light type="directional" name="sun"><direction>-.3 .3 -1</direction><diffuse>1 1 1 1</diffuse></light>
    <model name="apron"><static>true</static><link name="pavement">{scenery}</link></model>
    {person_model}{convoy(data,out)}</world></sdf>"""
    root = ET.fromstring(xml)
    ET.indent(root)
    ET.ElementTree(root).write(file)
    return file.resolve()

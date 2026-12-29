"""Harmonic fixture. +x runs along runway 09. Origin is the tug rear axle."""

from pathlib import Path
from math import cos, pi, sin
import gzip
import xml.etree.ElementTree as ET

from ..algorithms.vehicle import (
    BASE,
    TRACK,
    R,
    OFFSET,
    MAIN,
    LIFT,
    SCANNER_X,
    HEIGHT,
    HFOV,
)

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


def sensors():
    mount = pose(SCANNER_X, 0, HEIGHT)
    return f"""
    <sensor name="apron_camera" type="camera">{mount}
      <topic>/airport/rgb</topic><update_rate>5</update_rate><always_on>true</always_on>
      <camera><horizontal_fov>{HFOV}</horizontal_fov>
      <image><width>640</width><height>320</height><format>R8G8B8</format></image>
      <clip><near>0.1</near><far>70</far></clip></camera>
    </sensor>
    <sensor name="apron_lidar" type="gpu_lidar">{mount}
      <topic>/airport/scan</topic><update_rate>5</update_rate><always_on>true</always_on>
      <lidar><scan><horizontal><samples>1081</samples><resolution>1</resolution>
      <min_angle>-1.57</min_angle><max_angle>1.57</max_angle></horizontal></scan>
      <range><min>.1</min><max>45</max><resolution>.01</resolution></range></lidar>
    </sensor>"""


def convoy(data, out):
    plane = meshes(data, out, "lod2-", 5.0)
    # Both nose tyres are clamped above the pavement. Only main gear rolls.
    body = block("chassis", 1.36, 0, 0.74, 4.36, 1.70, 0.51, AMBER)
    body += block("hood", 2.64, 0, 1.12, 2.15, 2.48, 0.27, AMBER)
    body += block("glass", 3.16, 0, 1.64, 1.03, 2.1, 0.77, ".05 .16 .23")
    body += block("roof", 3.16, 0, 2.07, 1.18, 2.26, 0.105, WHITE)
    body += block("bumper", 3.73, 0, 0.56, 0.22, 2.6, 0.38, DARK)
    body += block("deck", -OFFSET, 0, 0.12, 1.74, 1.64, 0.12, DARK)
    body += block("strut", -OFFSET, 0, 1.35, 0.21, 0.21, 1.7, WHITE)
    wheel_z = 0.33 + LIFT
    for sign in (-1, 1):
        body += block(f"fork{sign}", -1.43, sign * 1.08, 0.45, 2.34, 0.44, 0.54, AMBER)
        body += block(
            f"lock{sign}", -OFFSET + sign * 0.414, 0, 0.43, 0.16, 1.38, 0.4, AMBER
        )
        body += block(
            f"beacon{sign}", 3.2, sign * 0.86, 2.22, 0.18, 0.18, 0.2, "1 .25 .01"
        )
        geom = f"<pose>{-OFFSET} {sign*.425} {wheel_z} {pi/2} 0 0</pose><geometry><cylinder><radius>.33</radius><length>.22</length></cylinder></geometry>"
        body += f'<visual name="captured{sign}">{geom}<material><diffuse>{DARK} 1</diffuse></material></visual><collision name="dual{sign}">{geom}</collision>'
    parts = [f"""<model name="tow">{pose(0,0,.002)}
      <link name="tug">{mass(18000,.78,.8,6.4,2.6,1.4)}{body}{sensors()}</link>
      <link name="jet">{pose(-OFFSET)}
        {mass(50000,-12,3.4,32,16,5)}{plane}
        <collision name="hull">{pose(-14,0,4)}<geometry><box><size>38.5 4.1 4.2</size></box></geometry></collision>
        <collision name="wings">{pose(-13.7,0,3)}<geometry><box><size>10.5 35.4 1</size></box></geometry></collision>
      </link>
      {axle('nose','tug','jet',pivot=pose(0,0,wheel_z),limit=.72)}"""]
    return "".join(parts) + wheels() + "</model>"


def wheels(aircraft_only=None):
    """Build the same wheel geometry for coupled and separate models."""
    parts = []
    for side, sign in [("l", 1), ("r", -1)]:
        knuckle = "steer_" + side
        if not aircraft_only:
            parts.append(
                f'<link name="{knuckle}">{pose(BASE,sign*TRACK/2,R)}{mass(40,0,0,.2,.2,.2)}</link>'
            )
            parts.append(axle(knuckle + "_joint", "tug", knuckle, limit=0.55))
        for id_, parent, x, y, r, w in [
            ("front", knuckle, BASE, TRACK / 2, R, 0.31),
            ("rear", "tug", 0, TRACK / 2, R, 0.31),
            ("main", "jet", -OFFSET - MAIN, 3.9, 0.60, 0.64),
        ]:
            if aircraft_only is not None and (id_ == "main") != aircraft_only:
                continue
            name = id_ + "_" + side
            cyl = f"<pose>0 0 0 {pi/2} 0 0</pose><geometry><cylinder><radius>{r}</radius><length>{w}</length></cylinder></geometry>"
            vis = (
                f'<visual name="tyre">{cyl}<material><diffuse>{DARK} 1</diffuse></material></visual>'
                if id_ != "main" or aircraft_only
                else ""
            )
            parts.append(
                f'<link name="{name}">{pose(x,sign*y,r)}{mass(110,0,0,r*2,w,r*2)}{vis}<collision name="wheel">{cyl}</collision></link>'
            )
            parts.append(axle(name + "_spin", parent, name, "0 1 0", limit=None))
    return "".join(parts)


def world(data, out, obstacles=(), person=(110, -30), second=None, start=None):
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
        scenery += paint(f"stop{sign}", 160 - OFFSET, y, 0.26, 6, AMBER)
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
    person_model = worker(*person) + (worker(*second, name="walker2") if second else "")
    file = out / "airport.sdf"
    xml = f"""<sdf version="1.10"><world name="airport">
    <physics name="fixed" type="ignored"><max_step_size>{STEP}</max_step_size><real_time_factor>0</real_time_factor></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-forcetorque-system" name="gz::sim::systems::ForceTorque"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine><headless>true</headless></plugin>
    <scene><ambient>.68 .68 .68 1</ambient></scene>
    <light type="directional" name="sun"><direction>-.3 .3 -1</direction><diffuse>1 1 1 1</diffuse></light>
    <model name="apron"><static>true</static><link name="pavement">{scenery}</link></model>
    {person_model}{convoy(data,out)}</world></sdf>"""
    root = ET.fromstring(xml)
    if start is not None:
        tow = root.find(".//model[@name='tow']")
        tow.find("pose").text = f"{start[0]} {start[1]} .002 0 0 0"
        jet = tow.find("link[@name='jet']")
        jet.find("pose").text = f"{-OFFSET} 0 0 0 0 {start[8]}"
        for sign, side in [(1, "l"), (-1, "r")]:
            yaw = start[8]
            x = -OFFSET - MAIN*cos(yaw) - sign*3.9*sin(yaw)
            y = -MAIN*sin(yaw) + sign*3.9*cos(yaw)
            tow.find(f"link[@name='main_{side}']/pose").text = f"{x} {y} .6 0 0 {yaw}"
        # Virtual aircraft-mounted scanner covers the tail and both flanks.
        sensor = ET.fromstring(ET.tostring(tow.find(".//sensor[@name='apron_lidar']")))
        sensor.set("name", "tail_lidar")
        sensor.find("pose").text = f"-33 0 1.14 0 0 {pi}"
        sensor.find("topic").text = "/airport/tail"
        sensor.find(".//samples").text = "1441"
        sensor.find(".//min_angle").text = str(-pi)
        sensor.find(".//max_angle").text = str(pi)
        jet.append(sensor)
    ET.indent(root)
    ET.ElementTree(root).write(file)
    return file.resolve()


def worker(x, y, name="walker", dummy=False):
    body = block("vest", 0, 0, 1.14, 0.42, 0.52, 0.65, "1 .33 .015")
    if dummy:
        body += block("bin", 0, 0, 0.43, 0.42, 0.52, 0.86, "1 .33 .015")
    else:
        body += block("helmet", 0, 0, 1.62, 0.28, 0.28, 0.31, AMBER)
        body += block("band", 0, 0, 1.07, 0.44, 0.54, 0.09, WHITE, False)
        for sign in (-1, 1):
            body += block(f"leg{sign}", 0, sign * 0.113, 0.4, 0.25, 0.17, 0.8, DARK)
            body += block(f"arm{sign}", 0, sign * 0.3, 1.18, 0.22, 0.10, 0.49, DARK)
    return f'<model name="{name}"><static>true</static>{pose(x,y)}<link name="worker">{body}</link></model>'

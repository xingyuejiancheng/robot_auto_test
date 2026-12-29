"""Two independent wheeled bodies in Gazebo. Load transfer is by contact only."""

from math import pi

from ..algorithms.vehicle import OFFSET
from .handling import slide
from .world import (
    AMBER,
    DARK,
    STEP,
    WHITE,
    axle,
    block,
    mass,
    pose,
    sensors,
    wheels,
    worker,
)

TAIL = 34.0
CAM_X = -0.86
TAG_X = 0.12
FOV = 1.2


def tractor(gap):
    camera = f"""<sensor name="capture" type="camera">{pose(CAM_X, 0, 1.1, pi)}
      <topic>/stand/dock</topic><update_rate>5</update_rate><always_on>true</always_on>
      <camera><horizontal_fov>{FOV}</horizontal_fov>
      <image><width>480</width><height>240</height><format>R8G8B8</format></image>
      <clip><near>.05</near><far>18</far></clip></camera></sensor>"""
    body = block("chassis", 1.36, 0, 0.74, 4.36, 1.70, 0.51, AMBER)
    body += block("cab", 2.9, 0, 1.26, 1.5, 2.1, 0.61, DARK)
    body += block("roof", 2.9, 0, 1.6, 1.58, 2.16, 0.08, WHITE)
    deck = block("crossbar", 0.61, 0, 0.28, 0.12, 2.2, 0.15, AMBER)
    jaws = ""
    for name, sign in (("left", 1), ("right", -1)):
        pads = "".join(
            block(f"pad{side}", side * 0.35, 0, 0.12, 0.10, 0.23, 0.12, AMBER) for side in (-1, 1)
        )
        pads = pads.replace(
            "</collision>",
            "<surface><friction><ode><mu>0.4</mu><mu2>0.4</mu2></ode></friction></surface></collision>",
        )
        pads += block("guide", 0, sign * 0.37, 0.25, 0.82, 0.06, 0.40, DARK)
        jaws += (
            f'<link name="{name}">{pose(-OFFSET, sign * 0.98)}'
            f"{mass(120, 0, 0.15, 0.8, 0.4, 0.25)}{pads}</link>"
            + slide(name, "deck", f"0 {-sign} 0", 0.01, 0.58)
        )
    return f"""<model name="tractor">{pose(gap, 0, 0.002)}
    <link name="tug">{mass(18000, 0.78, 0.8, 6.4, 2.6, 1.4)}{body}{camera}</link>
    {wheels(False)}
    <link name="deck">{pose(-OFFSET)}{mass(400, 0, 0.2, 1.74, 1.64, 0.3)}{deck}</link>
    {slide("deck", "tug", "0 0 1", 0, 0.23)}{jaws}</model>"""


def aircraft(marker):
    tail = sensors().replace(pose(3.9, 0, 1.15), pose(-TAIL, 0, 1.5, pi))
    hull = block("hull", -14, 0, 4, 38.5, 4.1, 4.2, WHITE)
    hull += block("wings", -13.7, 0, 3, 10.5, 35.4, 1, WHITE)
    hull += block("fin", -30, 0, 7.6, 4, 0.5, 6, DARK)
    nose = block("strut", 0, 0, 1.2, 0.18, 0.18, 1.76, WHITE)
    if marker:
        nose += block("target", TAG_X - 0.01, 0, 1.1, 0.02, 0.46, 0.21, "0 1 0", False)
    for name, sign in (("L", 1), ("R", -1)):
        tyre = (
            pose(0, sign * 0.425, 0.33) + "<geometry><sphere><radius>.33</radius></sphere></geometry>"
        )
        nose += f"""<collision name="wheel{name}">{tyre}</collision>
          <visual name="rubber{name}">{tyre}<material><diffuse>{DARK} 1</diffuse></material></visual>
          <sensor name="contact{name}" type="contact"><topic>/stand/{name}</topic>
          <contact><collision>wheel{name}</collision></contact></sensor>"""
    return f"""<model name="aircraft">{pose(0, 0, 0.002)}
    <link name="jet">{pose(-OFFSET)}{mass(50000, -12, 3.4, 32, 16, 5)}{hull}{tail}</link>
    {wheels(True)}
    <link name="column">{pose(-OFFSET)}{mass(180, 0, 0.55, 0.4, 0.4, 1.2)}</link>
    <link name="bogie">{pose(-OFFSET)}{mass(500, 0, 0.55, 0.7, 1.4, 1.7)}{nose}</link>
    {axle("nose", "jet", "column", pivot=pose(0, 0, 0.33), limit=0.72)}
    {axle("equalizer", "column", "bogie", "1 0 0", pivot=pose(0, 0, 0.33), limit=0.06)}</model>"""


def world(out, gap, person, closure, objects=(), marker=True, airport=None):
    out.mkdir(parents=True, exist_ok=True)
    pavement = block("ground", 0, 0, -0.15, 800, 800, 0.3, ".24 .29 .32")
    for name, x, y, length, width in objects:
        pavement += block(name, x, y, 1.5, length, width, 3, WHITE)
    barrier = ""
    if closure:
        _, x, y, length, width = closure
        barrier = f"""<model name="barrier"><static>true</static>{pose(x, y, -10)}
        <link name="wall">{block("closure", 0, 0, 1.5, length, width, 3, "1 0 .6")}</link></model>"""
    jet = aircraft(marker)
    scenery = ""
    if airport is not None:
        from .apron import airfield
        jet, pavement = airfield(out, airport, jet, pavement)
        scenery = "<background>.59 .76 .89 1</background>"
    file = out / "stand.sdf"
    file.write_text(f"""<sdf version="1.10"><world name="stand">
    <physics name="fixed" type="ignored"><max_step_size>{STEP}</max_step_size><real_time_factor>0</real_time_factor></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>
    <plugin filename="gz-sim-forcetorque-system" name="gz::sim::systems::ForceTorque"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine><headless>true</headless></plugin>
    <scene>{scenery}<ambient>.68 .68 .68 1</ambient></scene>
    <light type="directional" name="sun"><direction>-.3 .3 -1</direction><diffuse>1 1 1 1</diffuse></light>
    <model name="apron"><static>true</static><link name="pavement">{pavement}</link></model>
    {worker(*person)}{barrier}{tractor(gap)}{jet}</world></sdf>""")
    return file.resolve()

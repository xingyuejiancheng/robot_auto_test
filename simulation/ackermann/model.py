"""Generate the vehicle, test arena and matching occupancy map without remote assets."""
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

BASE = 1.0
TRACK = 0.64
RADIUS = 0.15
TIRE = 0.085
STEER = 0.4
MIN_RADIUS = BASE / math.tan(STEER)
LASER = (0.45, 0, 0.61)
# Map and SDF share the exact wall and landmark geometry (center x/y, size x/y).
BOXES = [(0, 5, 12, .1), (0, -5, 12, .1), (-6, 0, .1, 10), (6, 0, .1, 10),
         (-4, 2.5, .8, 1.4), (3.8, 3.2, 1.5, .65), (2.5, -3.2, .7, .7)]
DARK = "0.035 0.052 0.08 1"
BLUE = "0.02 0.35 0.52 1"
GOLD = "1 0.45 0.03 1"


def fmt(items):
    return " ".join(map(str, items))


def box(size):
    return f"<box><size>{fmt(size)}</size></box>"


def cylinder(radius, length):
    return f"<cylinder><radius>{radius}</radius><length>{length}</length></cylinder>"


def shape(name, geometry, xyz, color, roll=0, collision=False):
    body = f"<pose>{fmt(xyz)} {roll} 0 0</pose><geometry>{geometry}</geometry>"
    visual = f"""<visual name="{name}">{body}
    <material><ambient>{color}</ambient><diffuse>{color}</diffuse></material></visual>"""
    if collision:
        visual += f'<collision name="{name}_collision">{body}</collision>'
    return visual


def inertia(mass, moments, center=(0, 0, 0)):
    xx, yy, zz = moments
    return f"""<inertial><pose>{fmt(center)} 0 0 0</pose><mass>{mass}</mass>
    <inertia><ixx>{xx}</ixx><iyy>{yy}</iyy><izz>{zz}</izz></inertia></inertial>"""


def corner(axle, side, sign):
    x = BASE if axle == "front" else 0
    position = fmt((x, sign*TRACK/2, RADIUS))
    name = f"{axle}_{side}"
    parent = "base_link"
    carrier = ""
    if axle == "front":
        parent = f"{side}_knuckle"
        carrier = f"""
        <link name="{parent}"><pose>{position} 0 0 0</pose>
          {inertia(.5, (.001, .001, .001))}
          {shape('kingpin', cylinder(.024, .18), (0, 0, 0), DARK)}
        </link>
        <joint name="{side}_steer" type="revolute">
          <parent>base_link</parent><child>{parent}</child>
          <axis><xyz>0 0 1</xyz><limit><lower>-0.48</lower><upper>0.48</upper>
            <velocity>0.6</velocity><effort>80</effort></limit></axis>
        </joint>"""
    # Wheel link axes stay aligned with the chassis. Rotate only the cylinder.
    mass = 2.
    radial = mass*(3*RADIUS**2+TIRE**2)/12
    return carrier + f"""
    <link name="{name}"><pose>{position} 0 0 0</pose>
      {inertia(mass, (radial, mass*RADIUS**2/2, radial))}
      {shape('tire', cylinder(RADIUS, TIRE), (0, 0, 0), DARK, math.pi/2, True)}
      {shape('hub', cylinder(.09, TIRE+.005), (0, 0, 0), BLUE, math.pi/2)}
      {shape('marker', box((.07, .007, .014)), (.04, sign*(TIRE/2+.005), 0), GOLD)}
    </link>
    <joint name="{name}_spin" type="revolute">
      <parent>{parent}</parent><child>{name}</child>
      <axis><xyz>0 1 0</xyz><dynamics><damping>0.005</damping></dynamics></axis>
    </joint>"""


def vehicle():
    wheels = "".join(corner(axle, side, sign) for axle in ("front", "rear")
                     for side, sign in (("left", 1), ("right", -1)))
    # Harmonic uses wheel_base / sin(steering_limit) for its radius clamp.
    steering_limit = math.asin(BASE / MIN_RADIUS)
    return f"""
    <model name="rover" canonical_link="base_link">
      <pose>-2 -0.5 0.003 0 0 0</pose>
      <link name="base_link">
        {inertia(38, (1.15, 5.6, 6.4), (.47, 0, .27))}
        {shape('chassis', box((1.36, .42, .16)), (.5, 0, .245), BLUE, collision=True)}
        {shape('deck', box((1.12, .4, .11)), (.43, 0, .38), DARK, collision=True)}
        {shape('nose', box((.05, .4, .06)), (1.17, 0, .30), GOLD)}
        {shape('mast', cylinder(.035, .12), (.45, 0, .495), DARK)}
        {shape('lidar_housing', cylinder(.075, .045), (.45, 0, .565), GOLD)}
        <sensor name="lidar" type="gpu_lidar">
          <pose>{fmt(LASER)} 0 0 0</pose><gz_frame_id>laser</gz_frame_id>
          <topic>/scan</topic><update_rate>10</update_rate><always_on>true</always_on>
          <lidar><scan><horizontal><samples>360</samples><resolution>1</resolution>
            <min_angle>-3.14159265</min_angle><max_angle>3.14159265</max_angle>
          </horizontal></scan><range><min>0.08</min><max>16</max><resolution>0.01</resolution></range></lidar>
        </sensor>
      </link>
      {wheels}
      <plugin filename="gz-sim-ackermann-steering-system" name="gz::sim::systems::AckermannSteering">
        <left_joint>rear_left_spin</left_joint><right_joint>rear_right_spin</right_joint>
        <left_steering_joint>left_steer</left_steering_joint>
        <right_steering_joint>right_steer</right_steering_joint>
        <wheel_base>{BASE}</wheel_base><wheel_separation>{TRACK}</wheel_separation>
        <kingpin_width>{TRACK}</kingpin_width><wheel_radius>{RADIUS}</wheel_radius>
        <steering_limit>{steering_limit}</steering_limit><steer_p_gain>12</steer_p_gain>
        <topic>/cmd_vel</topic><odom_topic>/odom</odom_topic><tf_topic>/tf</tf_topic>
        <frame_id>odom</frame_id><child_frame_id>base_link</child_frame_id>
        <odom_publish_frequency>40</odom_publish_frequency>
      </plugin>
      <plugin filename="gz-sim-joint-state-publisher-system" name="gz::sim::systems::JointStatePublisher">
        <topic>/joints</topic>
      </plugin>
      <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
        <odom_topic>/truth</odom_topic><odom_frame>world</odom_frame>
        <robot_base_frame>rover</robot_base_frame><odom_publish_frequency>40</odom_publish_frequency>
      </plugin>
    </model>"""


def world(render=True):
    walls = "".join(shape(f"wall_{i}", box((w, h, 1.4)), (x, y, .7),
                          BLUE if i < 4 else GOLD, collision=True)
                    for i, (x, y, w, h) in enumerate(BOXES))
    sensors = """<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine></plugin>""" if render else ""
    return f"""<sdf version="1.9"><world name="arena">
    <physics name="step" type="ignored"><max_step_size>0.002</max_step_size>
      <real_time_factor>1</real_time_factor></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    {sensors}
    <light type="directional" name="sun"><pose>0 0 8 0 0 0</pose><direction>-.3 .2 -1</direction>
      <diffuse>1 1 1 1</diffuse></light>
    <model name="arena_geometry"><static>true</static><link name="walls">
      {shape('ground', box((14, 12, .1)), (0, 0, -.05), '0.75 0.8 0.83 1', collision=True)}
      {walls}
    </link></model>
    {vehicle()}</world></sdf>"""


def generate(directory, render=True):
    directory.mkdir(exist_ok=True, parents=True)
    tree = ET.fromstring(world(render))
    ET.indent(tree)
    ET.ElementTree(tree).write(directory / "arena.sdf", encoding="utf-8")
    # Also export a standalone model at the origin for use in other worlds.
    standalone = ET.fromstring(f'<sdf version="1.9">{vehicle()}</sdf>')
    standalone.find("model/pose").text = "0 0 0.003 0 0 0"
    ET.indent(standalone)
    ET.ElementTree(standalone).write(directory / "model.sdf", encoding="utf-8")
    width, height = 280, 240
    image = bytearray()
    for row in range(height):
        y = 6 - (row + .5)*.05
        for col in range(width):
            x = (col + .5)*.05 - 7
            occupied = any(abs(x-a) <= w/2 and abs(y-b) <= h/2 for a,b,w,h in BOXES)
            image.append(0 if occupied else 254)
    (directory / "arena.pgm").write_bytes(f"P5\n{width} {height}\n255\n".encode()+image)
    (directory / "arena.yaml").write_text(
        "image: arena.pgm\nresolution: 0.05\norigin: [-7.0,-6.0,0.0]\n"
        "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n")


if __name__ == "__main__":
    generate(Path(sys.argv[1]), "--physics-only" not in sys.argv)

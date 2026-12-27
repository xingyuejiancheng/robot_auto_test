"""Guided nose-gear test stand. Run in its own Gazebo process before/after towing."""

import json
from math import pi
from pathlib import Path
import sys

from .world import block, mass, pose, AMBER, DARK, STEP
from ..algorithms.vehicle import LIFT


def slide(name, parent, axis, start, travel):
    return f"""<joint name="{name}_slide" type="prismatic">
        <parent>{parent}</parent><child>{name}</child>
        <axis><xyz>{axis}</xyz><limit><lower>{-start}</lower>
        <upper>{travel-start}</upper><effort>200000</effort></limit></axis>
        </joint>"""


def stand(loaded):
    # Rail, two opposed side guides and deck. The ground stop supports the
    # independent nose assembly until the plate makes contact with both tyres.
    x, j, z = (0.0, 0.24, LIFT) if loaded else (1.4, 0.0, -0.01)
    moves = {"rail": x, "left": j, "right": j, "deck": z + 0.01, "wheels": max(0, z)}
    parts = [f"""<sdf version="1.10"><world name="handling">
    <physics name="fixed" type="ignored"><max_step_size>{STEP}</max_step_size><real_time_factor>0</real_time_factor></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <model name="loader">
    <link name="rail">{pose(x)}{mass(1000,0,0,2,2,.3)}</link>
    {slide("rail","world","1 0 0",x,1.4)}
    <link name="deck">{pose(x,0,z)}{mass(400,0,-.06,1.74,1.64,.12)}
    {block("plate",0,0,-.06,1.74,1.64,.12,DARK)}</link>
    {slide("deck","rail","0 0 1",z+.01,LIFT+.01)}"""]
    for side, sign in [("left", 1), ("right", -1)]:
        parts.append(f"""<link name="{side}">{pose(x,sign*(.83-j),z)}
            {mass(80,0,.22,.9,.1,.44)}{block("guide",0,0,.22,.9,.1,.44,AMBER)}
            </link>{slide(side,"deck",f"0 {-sign} 0",j,.24)}""")
    parts.append(f"""</model><model name="nose">
        <link name="wheels">{pose(0,0,.33+max(z,0))}{mass(5000,0,0,.66,1.1,.66)}""")
    for sign in (-1, 1):
        wheel = f"<pose>0 {sign*.425} 0 {pi/2} 0 0</pose><geometry><cylinder><radius>.33</radius><length>.22</length></cylinder></geometry>"
        parts.append(
            f'<collision name="tyre{sign}">{wheel}</collision><visual name="tyre{sign}">{wheel}</visual>'
        )
    parts.append(
        f'</link>{slide("wheels","world","0 0 1",max(z,0),.25)}</model></world></sdf>'
    )
    return "".join(parts), moves


def run(root, release):
    from gz import sim8 as gz

    name = "release" if release else "capture"
    file = root / (name + ".sdf")
    xml, start = stand(release)
    file.write_text(xml)
    fixture = gz.TestFixture(str(file.resolve()))
    joints = {}
    positions = dict(start)
    target = dict(start)
    trace = []
    previous = dict(start)
    velocity = dict(rail=0.32, left=0.10, right=0.10, deck=0.06)

    def drive(info, ecm):
        if not joints:
            world = gz.World(gz.world_entity(ecm))
            for key in start:
                model = gz.Model(
                    world.model_by_name(ecm, "nose" if key == "wheels" else "loader")
                )
                joint = gz.Joint(model.joint_by_name(ecm, key + "_slide"))
                joint.enable_position_check(ecm)
                joints[key] = joint
        for key, limit in velocity.items():
            error = target[key] - positions[key]
            speed = max(-limit, min(limit, error * 10))
            if key == "deck":
                v = (positions[key] - previous[key]) / STEP
                # Compensate for gravity when the tyres rest on the plate.
                mass_kg = 560 + (
                    5000
                    if positions[key] >= 0.0099
                    and (speed > 0 or positions["wheels"] > 0.0001)
                    else 0
                )
                force = mass_kg * (9.81 + 70 * (speed - v))
                joints[key].set_force(ecm, [max(-100000, min(force, 100000))])
            else:
                joints[key].set_velocity(ecm, [speed])
        previous.update(positions)

    def read(info, ecm):
        for key, joint in joints.items():
            positions[key] = start[key] + joint.position(ecm)[0]

    fixture.on_pre_update(drive)
    fixture.on_post_update(read)
    fixture.finalize()
    server = fixture.server()

    def move(phase, **goals):
        target.update(goals)
        stable = 0
        for _ in range(140):
            if not server.run(True, 10, False):
                raise RuntimeError("handling simulation interrupted")
            trace.append(dict(phase=phase, time=0.05 * len(trace), **positions))
            stable = (
                stable + 1
                if all(abs(positions[k] - v) < 0.003 for k, v in target.items())
                else 0
            )
            if stable >= 6:
                return
        raise RuntimeError(f"interlock: {phase}, {positions}")

    try:
        if release:
            move("LOCKED")
            move("LOWER", deck=0, wheels=0)
            move("OPEN", left=0, right=0)
            move("WITHDRAW", rail=1.4)
        else:
            move("ALIGN", rail=0)
            move("CLOSE", left=0.24, right=0.24)
            move("LIFT", deck=LIFT + 0.01, wheels=LIFT)
            move("LOCKED")
    finally:
        (root / (name + ".json")).write_text(json.dumps(trace, allow_nan=False))
    return positions


if __name__ == "__main__":
    print(run(Path(sys.argv[1]), sys.argv[2] == "release"))

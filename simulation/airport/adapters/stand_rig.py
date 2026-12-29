"""Manual stepping of the Harmonic server, including the headless Ogre2 renderer."""

from math import cos, hypot, sin
from time import monotonic, sleep

import numpy as np
from gz import sim8 as gz
from gz.math7 import Pose3d
from gz.msgs10.contacts_pb2 import Contacts
from gz.msgs10.image_pb2 import Image
from gz.msgs10.laserscan_pb2 import LaserScan
from gz.msgs10.wrench_pb2 import Wrench
from gz.transport13 import Node

from ..algorithms.vehicle import OFFSET, R
from .physics import Rig
from .world import STEP


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9


class StandRig:
    drive = Rig.drive
    drop_rgb = False
    deceleration = 0.8

    def image(self, msg):
        if not self.drop_rgb:
            Rig.image(self, msg)

    laser = Rig.laser

    def observer(self, msg):
        self.overview = stamp(msg), np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)

    def __init__(self, sdf, person, airport=False):
        self.bus = Node()
        self.links, self.contacts = {}, {}
        self.dock = self.scan = self.rgb = None
        self.peak = self.speed = self.steer = self.lift = self.close_to = 0.0
        self.stamp = -1.0
        self.tick = 0
        self.ref = self.prev = 0.0
        self.person = person
        self.deploy = None
        self.barrier = None
        self.brake = True
        self.topics = []
        self.overview = None
        self.airport = airport
        if airport:
            self.bus.subscribe(Image, "/stand/overview", self.observer)
            self.topics.append("/stand/overview")
        for topic, kind, callback in (
            ("/stand/dock", Image, self.camera),
            ("/airport/rgb", Image, self.image),
            ("/airport/scan", LaserScan, self.laser),
            ("/airport/load", Wrench, self.load),
            ("/world/stand/model/aircraft/link/bogie/sensor/contactL/contact", Contacts, self.contact),
            ("/world/stand/model/aircraft/link/bogie/sensor/contactR/contact", Contacts, self.contact),
        ):
            self.bus.subscribe(kind, topic, callback)
            self.topics.append(topic)
        self.fixture = gz.TestFixture(str(sdf))
        self.fixture.on_pre_update(self.before)
        self.fixture.on_post_update(self.after)
        self.fixture.finalize()
        self.server = self.fixture.server()
        self.advance(0.0, 0.0, 0.5)

    def load(self, msg):
        self.peak = max(self.peak, hypot(msg.force.x, msg.force.y))
        self.stamp = stamp(msg)
        self.vertical = msg.force.z

    def camera(self, msg):
        self.dock = stamp(msg), np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)

    def contact(self, msg):
        for pair in msg.contact:
            a, b = pair.collision1.name, pair.collision2.name
            for name, other in ((a, b), (b, a)):
                if name.endswith(("wheelL", "wheelR")):
                    self.contacts[name[-1], other.split("::")[-1]] = stamp(msg)

    def before(self, info, ecm):
        if not self.links:
            world = gz.World(gz.world_entity(ecm))
            tug = gz.Model(world.model_by_name(ecm, "tractor"))
            jet = gz.Model(world.model_by_name(ecm, "aircraft"))
            self.walker = gz.Model(world.model_by_name(ecm, "walker"))
            self.worker = gz.Link(self.walker.canonical_link(ecm))
            for name in ("tug", "jet", "bogie"):
                model = tug if name == "tug" else jet
                self.links[name] = gz.Link(model.link_by_name(ecm, name))
            self.joints = {}
            for model, names in (
                (
                    tug,
                    (
                        "rear_l_spin",
                        "rear_r_spin",
                        "steer_l_joint",
                        "steer_r_joint",
                        "left_slide",
                        "right_slide",
                        "deck_slide",
                    ),
                ),
                (jet, ("nose", "main_l_spin", "main_r_spin")),
            ):
                for name in names:
                    joint = gz.Joint(model.joint_by_name(ecm, name))
                    joint.enable_position_check(ecm)
                    self.joints[name] = joint
        if self.deploy is not None:
            world = gz.World(gz.world_entity(ecm))
            barrier = gz.Model(world.model_by_name(ecm, "barrier"))
            self.barrier = gz.Link(barrier.canonical_link(ecm))
            barrier.set_world_pose_cmd(ecm, Pose3d(*self.deploy, 0.0, 0.0, 0.0, 0.0))
            self.deploy = None
        if self.tick % 20 == 0:
            self.walker.set_world_pose_cmd(ecm, Pose3d(*self.person, 0, 0, 0, 0))
        self.drive(ecm, self.deceleration)
        # Slow at first contact and before touchdown. The loaded springs
        # deflect before ground contact, so start slowing above that point.
        rate = 0.006 if self.ref < 0.031 else 0.045
        if self.ref < 0.062 and self.lift < self.ref:
            rate = 0.004
        for name, target, bound in (
            ("left", self.close_to, 0.20),
            ("right", self.close_to, 0.20),
            ("deck", self.lift, rate),
        ):
            joint = self.joints[name + "_slide"]
            error = target - (joint.position(ecm) or [0])[0]
            if name == "deck":
                z = self.lift - error
                self.ref += max(-bound * STEP, min(bound * STEP, 10 * STEP * (self.lift - self.ref)))
                force = 640 * 9.81 + 3.5e6 * (self.ref - z) - 95000 * (z - self.prev) / STEP
                self.prev = z
                joint.set_force(ecm, [max(-90000, min(120000, force))])
            else:
                joint.set_velocity(ecm, [max(-bound, min(bound, 8 * error))])
        for side in ("l", "r"):
            spin = self.joints["main_" + side + "_spin"]
            if self.brake:
                spin.set_velocity(ecm, [0.0])
            else:
                spin.set_force(ecm, [0.0])

    def after(self, info, ecm):
        self.tick += 1
        if self.tick % 20:
            return
        tug, jet, bogie = (link.world_pose(ecm) for link in self.links.values())
        x, y, t = tug.pos().x(), tug.pos().y(), tug.rot().yaw()
        self.state = (
            x,
            y,
            t,
            x - OFFSET * cos(t),
            y - OFFSET * sin(t),
            t,
            bogie.pos().x(),
            bogie.pos().y(),
            jet.rot().yaw(),
        )
        if self.airport:
            self.bodies = {
                key: (p.pos().x(), p.pos().y(), p.pos().z(), p.rot().roll(), p.rot().pitch(), p.rot().yaw())
                for key, p in zip(("tractor", "jet", "bogie"), (tug, jet, bogie))
            }
            self.wheel_angles = [
                self.joints[side].position(ecm)[0] for side in
                ("steer_l_joint", "steer_r_joint", "rear_l_spin", "rear_r_spin", "main_l_spin", "main_r_spin")
            ]
        self.height = bogie.pos().z()
        self.pitch = jet.rot().pitch()
        self.yaw = bogie.rot().yaw()
        self.joint = self.joints["nose"].position(ecm)[0]
        self.slides = [
            self.joints[name + "_slide"].position(ecm)[0] for name in ("left", "right", "deck")
        ]
        if self.tick % 40 == 0:
            self.sensor_pose = self.state
        p = self.worker.world_pose(ecm).pos()
        self.observed = (p.x(), p.y())
        if self.barrier is not None:
            p = self.barrier.world_pose(ecm).pos()
            self.wall = (p.x(), p.y(), p.z())
        dist = sum(self.joints["rear_" + s + "_spin"].position(ecm)[0] for s in ("l", "r")) * R / 2
        self.encoder = (dist - getattr(self, "distance", dist)) / (20 * STEP)
        self.distance = dist

    def advance(self, v, steering, dt=0.2):
        self.cmd, self.ramp, self.peak = (v, steering), 0.30, 0.0
        if not self.server.run(True, round(dt / STEP), False):
            raise RuntimeError("Gazebo stepping failed")
        self.now = self.tick * STEP
        deadline = monotonic() + (12 if self.tick <= 100 else 1)
        while monotonic() < deadline:
            if self.fresh() or self.drop_rgb:
                break
            sleep(0.002)
        return self.state

    def fresh(self):
        return (
            all(
                frame is not None and abs(frame[0] - self.now + 0.1) < 0.015
                for frame in (self.dock, self.rgb, self.scan)
            )
            and abs(self.stamp - self.now) < 0.03
        )

    def close(self):
        for topic in self.topics:
            self.bus.unsubscribe(topic)
        self.server = self.fixture = None

"""Synchronous DART simulation using the Gazebo Harmonic Python API."""

from math import atan, tan, hypot, cos, sin
from time import monotonic, sleep
from gz.msgs10.image_pb2 import Image
from gz.msgs10.laserscan_pb2 import LaserScan
import numpy as np
from gz import sim8 as gz
from gz.transport13 import Node
from gz.msgs10.wrench_pb2 import Wrench
from gz.math7 import Pose3d
from .world import STEP
from ..algorithms.vehicle import BASE, TRACK, R, OFFSET


class Rig:
    def __init__(self, sdf, person, second=None, pushback=False):
        self.pushback = pushback
        self.tail = None
        self.second = second
        self.force = self.speed = self.peak = 0.0
        self.stamp = -1.0
        self.bus = Node()
        self.bus.subscribe(Wrench, "/airport/load", self.load)
        self.rgb = self.scan = None
        self.bus.subscribe(Image, "/airport/rgb", self.image)
        self.bus.subscribe(LaserScan, "/airport/scan", self.laser)
        if pushback:
            self.bus.subscribe(LaserScan, "/airport/tail", self.tail_scan)
        self.fixture = gz.TestFixture(str(sdf))
        self.fixture.on_pre_update(self.before)
        self.fixture.on_post_update(self.after)
        self.fixture.finalize()
        self.server = self.fixture.server()
        self.links = {}
        self.cmd = 0.0, 0.0
        self.steer = 0.0
        self.person = person
        self.tick = 0
        self.advance(0, 0, self.person, 0.5)

    def image(self, msg):
        stamp = msg.header.stamp
        self.rgb = (
            stamp.sec + stamp.nsec * 1e-9,
            np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3),
        )

    def laser(self, msg):
        stamp = msg.header.stamp
        self.scan = (
            stamp.sec + stamp.nsec * 1e-9,
            msg.angle_min,
            msg.angle_step,
            tuple(msg.ranges),
        )

    def tail_scan(self, msg):
        stamp = msg.header.stamp
        self.tail = (stamp.sec + stamp.nsec * 1e-9, msg.angle_min,
                     msg.angle_step, tuple(msg.ranges))

    def close(self):
        if self.pushback:
            self.bus.unsubscribe("/airport/tail")
        for topic in ("load", "scan", "rgb"):
            self.bus.unsubscribe("/airport/" + topic)
        self.server = None
        self.fixture = None

    def load(self, msg):
        self.force = hypot(msg.force.x, msg.force.y)
        self.peak = max(self.peak, self.force)
        self.stamp = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nsec

    def before(self, info, ecm):
        if not self.links:
            world = gz.World(gz.world_entity(ecm))
            self.walker = gz.Model(world.model_by_name(ecm, "walker"))
            if self.second:
                self.other = gz.Model(world.model_by_name(ecm, "walker2"))
                self.other_link = gz.Link(self.other.canonical_link(ecm))
            self.worker = gz.Link(self.walker.canonical_link(ecm))
            model = gz.Model(world.model_by_name(ecm, "tow"))
            for name in ("tug", "jet"):
                self.links[name] = gz.Link(model.link_by_name(ecm, name))
            self.joints = {
                name: gz.Joint(model.joint_by_name(ecm, name))
                for name in (
                    "rear_l_spin",
                    "rear_r_spin",
                    "steer_l_joint",
                    "steer_r_joint",
                    "nose",
                )
            }
            for joint in self.joints.values():
                joint.enable_position_check(ecm)
        if self.tick % 20 == 0:
            if self.second:
                self.other.set_world_pose_cmd(ecm, Pose3d(*self.second, 0, 0, 0, 0))
            self.walker.set_world_pose_cmd(ecm, Pose3d(*self.person, 0, 0, 0, 0))
        self.drive(ecm)

    def drive(self, ecm, deceleration=0.8):
        speed, delta = self.cmd
        if self.speed < 0 or speed < 0:
            lower, upper = -self.ramp, deceleration
        else:
            lower, upper = -deceleration, self.ramp
        self.speed += max(lower * STEP, min(upper * STEP, speed - self.speed))
        v = self.speed
        # Limit steering travel at the physics tick. Instantaneous rear-wheel
        # differential commands can otherwise twist the cradle before the servo moves.
        self.steer += max(
            -0.11 * STEP, min(0.11 * STEP, 3.5 * (delta - self.steer) * STEP)
        )
        k = tan(self.steer) / BASE
        for side, sign in [("l", 1), ("r", -1)]:
            scale = 1 - sign * k * TRACK / 2
            self.joints["rear_" + side + "_spin"].set_velocity(ecm, [v * scale / R])
            servo = self.joints["steer_" + side + "_joint"]
            current = (servo.position(ecm) or [0])[0]
            servo.set_velocity(
                ecm, [min(0.45, max(-0.45, 12 * (atan(k * BASE / scale) - current)))]
            )

    def after(self, info, ecm):
        self.tick += 1
        if self.tick % 20:
            return
        poses = [link.world_pose(ecm) for link in self.links.values()]
        self.state = tuple(
            coord for p in poses for coord in (p.pos().x(), p.pos().y(), p.rot().yaw())
        )
        x, y, t, nx, ny, a = self.state
        self.state = (x, y, t, x - OFFSET * cos(t), y - OFFSET * sin(t), t, nx, ny, a)
        if self.tick % 40 == 0:
            self.sensor_pose = self.state[:3]
            if self.pushback:
                self.sensor_joint = self.joints["nose"].position(ecm)[0]
        p = self.worker.world_pose(ecm).pos()
        self.observed_person = (p.x(), p.y())
        if self.second:
            q = self.other_link.world_pose(ecm).pos()
            self.observed_second = (q.x(), q.y())
        distance = (
            sum(
                self.joints["rear_" + side + "_spin"].position(ecm)[0]
                for side in ("l", "r")
            )
            * R
            / 2
        )
        self.encoder = (distance - getattr(self, "distance", distance)) / (20 * STEP)
        self.distance = distance
        self.front_angles = [
            self.joints["steer_" + side + "_joint"].position(ecm)[0]
            for side in ("l", "r")
        ]
        self.joint = self.joints["nose"].position(ecm)[0]

    def advance(self, v, d, person, dt=0.2, ramp=0.45):
        self.ramp = ramp
        self.peak = 0.0
        self.cmd = v, d
        self.person = person
        if not self.server.run(True, round(dt / STEP), False):
            raise RuntimeError("Gazebo did not complete tick")
        # Render at multiples of 200 ms. Wait for both sensor callbacks.
        end = monotonic() + 3.0
        while monotonic() < end:
            if (
                self.rgb
                and self.scan
                and self.rgb[0] >= self.tick * STEP - 0.11
                and abs(self.rgb[0] - self.scan[0]) < 0.01
                and (not self.pushback or
                     (self.tail and abs(self.tail[0]-self.rgb[0]) < .01))
                and self.stamp >= self.tick * STEP - 0.03
            ):
                break
            sleep(0.002)
        return self.state

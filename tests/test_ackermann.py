import math
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

from simulation.ackermann.model import BASE, MIN_RADIUS, TRACK, generate, world


class Ackermann(unittest.TestCase):
    def test_drivetrain(self):
        model = ET.fromstring(world()).find("./world/model[@name='rover']")
        joints = {j.get("name"): j for j in model.findall("joint")}
        self.assertEqual(len(joints), 6)
        self.assertEqual(len(model.findall("link")), 7)
        self.assertIsNone(model.find("plugin[@name='gz::sim::systems::DiffDrive']"))
        plugin = model.find("plugin[@name='gz::sim::systems::AckermannSteering']")
        self.assertAlmostEqual(BASE / math.sin(float(plugin.findtext("steering_limit"))), MIN_RADIUS)
        for side, sign in [("left", 1), ("right", -1)]:
            self.assertEqual(plugin.findtext(f"{side}_joint"), f"rear_{side}_spin")
            steer = joints[plugin.findtext(f"{side}_steering_joint")]
            self.assertEqual(steer.findtext("axis/xyz"), "0 0 1")
            self.assertGreater(float(steer.findtext("axis/limit/upper")),
                               math.atan(BASE / (MIN_RADIUS - TRACK/2)))
            for axle, x in [("front", BASE), ("rear", 0)]:
                wheel = f"{axle}_{side}"
                joint = joints[wheel+"_spin"]
                self.assertEqual(joint.findtext("parent"), steer.findtext("child") if x else "base_link")
                self.assertEqual(joint.findtext("axis/xyz"), "0 1 0")
                link = model.find(f"link[@name='{wheel}']")
                self.assertEqual(list(map(float, link.findtext("pose").split()[:2])), [x, sign*TRACK/2])
                self.assertIsNotNone(link.find("collision/geometry/cylinder"))

    def test_map_alignment(self):
        with tempfile.TemporaryDirectory() as tmp:
            generate(Path(tmp))
            pixels = (Path(tmp)/"arena.pgm").read_bytes().split(b"\n", 3)[3]
            self.assertEqual(len(pixels), 280*240)
            for x, y, expected in [(-2, -.5, 254), (-4, 2.5, 0), (6, 1, 0), (0, 0, 254)]:
                self.assertEqual(pixels[int((6-y)*20)*280 + int((x+7)*20)], expected)

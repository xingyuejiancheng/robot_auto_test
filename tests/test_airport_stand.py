import unittest
from dataclasses import asdict
from math import pi
from pathlib import Path
from tempfile import TemporaryDirectory
from xml.etree import ElementTree

from simulation.airport.adapters.stand_world import world
from simulation.airport.algorithms.planning import INITIAL, sweep
from simulation.airport.algorithms.routing import Stand
from simulation.airport.algorithms.rtk import train_state
from simulation.airport.algorithms.stand_control import Pilot, TailWatch
from simulation.airport.algorithms.tracking import Tracker
from simulation.airport.algorithms.vehicle import OFFSET
from simulation.airport.application.stand_verify import verify


class StandTest(unittest.TestCase):
    def test_heading_wrap_does_not_sweep_a_full_circle(self):
        a = train_state((0, 0, pi - 0.001), 0, OFFSET)
        b = train_state((0, 0, -pi + 0.001), 0, OFFSET)
        self.assertGreater(sweep(a, b, [("cart", -20, 0, 1, 1)])[0], 10)
        self.assertLess(sweep(a, b, [("cart", 20, 0, 1, 1)])[0], 0)

    def test_no_permanent_coupler(self):
        with TemporaryDirectory() as d:
            xml = ElementTree.parse(world(Path(d), 6, (-49, -18), None))
        for name in ("aircraft", "tractor"):
            model = xml.find(f"./world/model[@name='{name}']")
            links = {e.attrib["name"] for e in model.findall("link")}
            for joint in model.findall("joint"):
                self.assertIn(joint.findtext("parent"), links)
                self.assertIn(joint.findtext("child"), links)
        self.assertEqual(len(xml.findall(".//sensor[@type='contact']")), 2)
        self.assertEqual(len(xml.findall(".//sensor[@type='camera']")), 2)

    def test_alternate_stand_and_hold(self):
        goal = Stand(-78.0, 20.0, -pi / 6)
        pilot = Pilot(INITIAL, goal, [])
        self.assertIn(-1, [d for d, _ in pilot.legs])
        self.assertTrue(goal.matches(pilot.legs[-1][1][-1][0]))
        self.assertEqual(pilot.command(INITIAL, 0.0, False, True), (0.0, 0.0))
        self.assertFalse(pilot.done)
        self.assertFalse(Pilot(INITIAL, goal, [("wall", -78, 20, 3, 3)]).legs)

    def test_lost_person_does_not_release(self):
        class Camera:
            def __init__(self):
                self.frames = iter([[(-49.0, 8.0)]] + [[]] * 8)

            def project(self, *_):
                points = next(self.frames)
                return points, [{"position": p, "score": 0.8} for p in points]

        watch = TailWatch.__new__(TailWatch)
        watch.tracker, watch.fusion = Tracker(), Camera()
        watch.pending, watch.clear = set(), 5
        for _ in range(9):
            self.assertTrue(watch.update(INITIAL, 34.0, None, None, [])["hold"])

    def test_goal_is_not_read_from_output(self):
        with self.assertRaisesRegex(ValueError, "unexpected stand pose"):
            verify({"goal": asdict(Stand(5, 3, 1.3))}, Stand(5, 3, 1.1))

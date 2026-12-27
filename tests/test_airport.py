import math
import unittest

from simulation.airport.algorithms.planning import (
    INITIAL,
    STANDS,
    apron,
    clearance,
    move,
    plan,
    sweep,
)
from simulation.airport.algorithms.safety import Guard, detect
from simulation.airport.algorithms.tracking import Crossing, Track
from simulation.airport.algorithms.perception import cloud
from simulation.airport.adapters.world import world, OFFSET, LIFT
from tempfile import TemporaryDirectory
from pathlib import Path
import xml.etree.ElementTree as ET
import gzip


class Airport(unittest.TestCase):
    def test_wing_and_tail(self):
        for x, y, part in [(-16, 17, "wings"), (-31, 6, "tail"), (3.8, 1, "tug")]:
            gap, actual, _ = clearance(INITIAL, [("cart", x, y, 0.5, 0.5)])
            self.assertLess(gap, 0)
            self.assertEqual(actual, part)

    def test_crossing_between_clear_endpoints(self):
        obs = [("post", 8, 0, 0.1, 0.1)]
        end = move(INITIAL, 60, 0)
        self.assertGreater(min(clearance(p, obs)[0] for p in (INITIAL, end)), 0)
        self.assertLessEqual(sweep(INITIAL, end, obs)[0], 0)
        self.assertLessEqual(sweep(INITIAL, INITIAL, [], ((0, -5), (0, 5)))[0], 0)

    def test_feasible_and_blocked(self):
        for stand in STANDS:
            route, rejected = plan(stand, apron(stand))
            self.assertIsNotNone(route)
            self.assertIn("wings", [entry[1] for entry in rejected])
            self.assertIsNone(plan(stand, apron(stand, True))[0])

    def test_range_clustering_and_occlusion(self):
        ranges = [15.1] * 7
        points = cloud(INITIAL[:3], (0, 0.11, 0.008, ranges))
        candidates = detect(points, [])
        self.assertEqual(len(candidates), 1)
        self.assertLess(math.dist(candidates[0], (19, 2)), 0.35)
        self.assertFalse(detect(points, [("truck", 19, 2, 3, 5)]))
        crossing = Crossing()
        self.assertTrue(crossing.update([Track(1, *candidates[0])], 0, 0))
        self.assertTrue(crossing.update([], 0, 0))
        self.assertFalse(crossing.update([Track(1, 19, 23)], 0, 0))

    def test_facade_returns_and_braking(self):
        samples = [(176.965, y * 0.1) for y in range(6)]
        self.assertFalse(detect(samples, [("terminal", 186, 0, 18, 142)]))
        # An obstacle detached from the wall must still be detected.
        self.assertEqual(
            len(
                detect(
                    [(x - 0.5, y) for x, y in samples], [("terminal", 186, 0, 18, 142)]
                )
            ),
            1,
        )
        guard = Guard()
        self.assertEqual(guard.limit(2.0, 0.0, 1.0, INITIAL, [], 160, True), 0.0)
        self.assertEqual(
            guard.limit(2.0, 0.0, 1.0, INITIAL, [("crate", 5, 0, 1, 1)], 160, False),
            0.0,
        )
        self.assertEqual(guard.trip, "CLEARANCE")

    def test_locked_cup(self):
        with TemporaryDirectory() as directory:
            folder = Path(directory)
            (folder / "lod2-test.obj.gz").write_bytes(gzip.compress(b"v 0 0 0"))
            model = ET.parse(world(folder, folder)).find("./world/model[@name='tow']")
            self.assertIsNone(model.find("link[@name='bar']"))
            self.assertEqual(model.findtext("joint[@name='nose']/parent"), "tug")
            self.assertEqual(model.findtext("joint[@name='nose']/child"), "jet")
            self.assertEqual(
                len(model.findall("link[@name='tug']/collision[@name='dual1']")), 1
            )
            self.assertAlmostEqual(
                float(model.findtext("joint[@name='nose']/pose").split()[2]),
                LIFT + 0.33,
            )
            self.assertEqual(
                {a.get("type") for a in model.findall("link/sensor")},
                {"camera", "gpu_lidar"},
            )
        p = move(INITIAL, 0.3, 0.12)
        self.assertAlmostEqual(math.dist(p[:2], p[6:8]), OFFSET)
        self.assertEqual(p[3:5], p[6:8])
        self.assertLess(p[8], 0)

    def test_hysteresis_and_stop_latch(self):
        guard = Guard()
        guard.update(-15, 36)
        self.assertEqual(guard.warnings, {"ANGLE", "LOAD"})
        guard.update(14, 0)
        self.assertEqual(guard.warnings, {"ANGLE"})
        guard.update(0, 72)
        guard.update(0, 0)
        self.assertEqual(guard.trip, "LOAD")
        for angle, force, stale, reason in [
            (-32, 0, False, "ANGLE"),
            (None, 0, False, "SENSOR"),
            (0, math.nan, False, "SENSOR"),
            (0, 0, True, "SENSOR"),
        ]:
            guard = Guard()
            guard.update(angle, force, stale)
            self.assertEqual(guard.trip, reason)

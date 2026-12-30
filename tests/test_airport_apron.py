"""Independent checks on the terminal scene and the delivered A12 mission."""

import hashlib
import json
import math
import unittest
from itertools import pairwise
from pathlib import Path
from tempfile import TemporaryDirectory
from xml.etree import ElementTree

from simulation.airport.adapters.apron import obstacles
from simulation.airport.adapters.stand_world import world
from simulation.airport.algorithms.planning import sweep
from simulation.airport.algorithms.routing import Stand
from simulation.airport.application.stand_verify import verify
from simulation.airport.assets import CACHE, prepare
from simulation.airport.presentation.stand_report import read_run

ROOT = Path(__file__).resolve().parents[1] / "docs" / "apron-demo"


class Apron(unittest.TestCase):
    def test_apron_run(self):
        run = read_run(ROOT)
        request = json.loads((ROOT / "request.json").read_text())
        self.assertEqual(request["apron"], "A12")
        self.assertEqual(request["obstacles"], [list(r) for r in obstacles()])
        self.assertEqual(request["obstacles"], run["obstacles"])
        self.assertEqual(run["closure"], ["road", -58.0, 10.0, 3.0, 3.0])
        self.assertEqual(run["result"], "COMPLETE")
        checked = verify(run, Stand(-95, -35, math.pi / 4))
        self.assertEqual(checked["workerFrames"], 148)
        self.assertGreater(checked["actualGap"], 3.4)
        self.assertLess(checked["rearError"], 0.02)
        observed = []
        for f in run["frames"]:
            for body, i in (("jet", 6), ("tractor", 0), ("bogie", 6)):
                p = f["bodies"][body]
                self.assertLess(math.dist(p[:2], f["state"][i : i + 2]), 0.01)
                if body != "bogie":
                    self.assertAlmostEqual(p[5], f["state"][i + 2])
            self.assertAlmostEqual(f["bodies"]["bogie"][2], f["height"])
            if "observer" in f:
                t, name = f["observer"]
                observed.append(t)
                self.assertLess(abs(f["t"] - t), 0.65)
                data = (ROOT / name).read_bytes()
                self.assertEqual(data[:8], b"\x89PNG\r\n\x1a\n")
                self.assertEqual(int.from_bytes(data[16:20], "big"), 960)
                self.assertEqual(int.from_bytes(data[20:24], "big"), 540)
        self.assertEqual(len(observed), 41)
        self.assertTrue(all(4.98 <= b - a <= 5.02 for a, b in pairwise(observed)))

    def test_occupied_areas_and_route(self):
        run = read_run(ROOT)
        closest = []
        for a, b in pairwise(run["frames"]):
            objects = run["obstacles"].copy()
            if b["wall"] or b.get("replan"):
                objects.append(run["closure"])
            gap = sweep(a["state"], b["state"], objects, (a["person"], b["person"]))
            self.assertGreater(gap[0], 0)
            self.assertAlmostEqual(gap[0], b["gap"][0], places=7)
            closest.append(gap)
        self.assertEqual(min(closest)[1:], ("fuselage", "bridge_12"))
        self.assertGreater(min(g for g, _, name in closest if name == "road"), 3.6)

    @unittest.skipUnless(
        (CACHE / "lod2-tire.obj.gz").exists(), "prepare the companion airliner first"
    )
    def test_world_matches_recorded_sdf(self):
        with TemporaryDirectory() as d:
            folder = Path(d)
            path = world(
                folder,
                6.0,
                (-49.0, -18.0),
                ("road", -58.0, 10.0, 3.0, 3.0),
                airport=prepare(),
            )
            files = {
                f.name: hashlib.sha256(f.read_bytes()).hexdigest()
                for f in folder.iterdir()
            }
            self.assertEqual(files, json.loads((ROOT / "world.json").read_text()))
            root = ElementTree.parse(path)
            pavement = root.find(".//link[@name='pavement']")
            for name, x, y, l, w in obstacles():
                collision = pavement.find(f"./collision[@name='{name}_c']")
                self.assertEqual(
                    list(map(float, collision.findtext("pose").split()))[:2], [x, y]
                )
                self.assertEqual(
                    list(map(float, collision.findtext("geometry/box/size").split()))[
                        :2
                    ],
                    [l, w],
                )
            self.assertEqual(len(root.findall(".//sensor[@type='camera']")), 3)
            self.assertIsNotNone(root.find(".//link[@name='jet']/visual/geometry/mesh"))
            self.assertIsNotNone(
                root.find(".//link[@name='jet']/collision[@name='wings_c']")
            )

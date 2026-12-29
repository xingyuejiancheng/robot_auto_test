"""Independent checks on physical evidence. No simulator, renderer or network."""

import importlib.util
import json
import math
import unittest
from itertools import pairwise
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace

from simulation.airport.adapters.stand_world import TAIL
from simulation.airport.algorithms.planning import apron, sweep
from simulation.airport.algorithms.routing import Stand
from simulation.airport.algorithms.rtk import Receiver
from simulation.airport.algorithms.stand_control import TailWatch
from simulation.airport.algorithms.tracking import Tracker
from simulation.airport.application.stand_verify import verify
from simulation.airport.presentation.stand_report import read_run, report
from simulation.airport.stand_check import CASES, requested_goal

ROOT = Path(__file__).resolve().parents[1] / "docs" / "stand-gazebo"


class Archive(unittest.TestCase):
    def test_recorded_stops_and_stands(self):
        suite = json.loads((ROOT / "summary.json").read_text())
        self.assertEqual(suite.keys(), CASES.keys())
        for case, (expected, args) in CASES.items():
            with self.subTest(case=case):
                folder = ROOT / case
                request = json.loads((folder / "request.json").read_text())
                run = read_run(folder)
                goal = requested_goal(args)
                self.assertEqual(Stand(**request["goal"]), goal)
                self.assertEqual(run["result"], expected)
                self.assertEqual(suite[case]["observed"], expected)
                self.assertEqual(suite[case]["code"], int(expected != "COMPLETE"))
                self.assertEqual(suite[case]["command"][4:-2], args.split())
                self.assertTrue(suite[case]["passed"])
                for key in ("obstacles", "closure", "crossing", "fault"):
                    self.assertEqual(request[key], run[key])
                metrics = verify(run, goal)
                saved = json.loads((folder / "metrics.json").read_text())
                self.assertEqual(saved, suite[case]["metrics"])
                self.assertEqual(metrics.keys(), saved.keys())
                for key, value in metrics.items():
                    if isinstance(value, float):
                        self.assertAlmostEqual(value, saved[key], places=8)
                    else:
                        self.assertEqual(value, saved[key])
                frames = run["frames"]
                for f in frames:
                    if f["trip"] or f.get("hold") or f.get("replan"):
                        self.assertEqual(f["deceleration"], 0.8)
                self.assertLess(
                    max(abs(frames[-1][k]) for k in ("speed", "encoder")), 0.012
                )
                if expected != "COMPLETE":
                    self.assertEqual(frames[-1]["trip"], expected)
                    self.assertNotIn("LOWER", [f["phase"] for f in frames])
                    self.assertFalse(any(f["command"] for f in frames if f["trip"]))
                if expected == "BLOCKED":
                    self.assertIsNone(run["plans"][-1]["steps"])
                    self.assertTrue(run["plans"][0]["steps"])
                    self.assertIsNotNone(frames[-1]["wall"])
                if expected == "SENSOR":
                    self.assertGreater(frames[-1]["t"] - frames[-1]["cameraTime"], 0.2)
                if expected == "RTK":
                    self.assertIsNone(frames[-1]["estimate"])

    def test_detour_raw_evidence(self):
        run = read_run(ROOT / "detour")
        frames = run["frames"]
        rx = Receiver()
        for f in frames:
            t = f["t"]
            for a, b in zip(rx.fix(*f["nmea"], t, t, t), f["estimate"]):
                self.assertAlmostEqual(a, b, places=8)
            for stamp in ("tagTime", "scannerTime", "cameraTime"):
                self.assertAlmostEqual(f[stamp], t - 0.1, delta=0.015)
            self.assertLess(f["load"], 72)
            self.assertLess(abs(f["angle"]), 32)
        self.assertTrue(any(f["speed"] < -0.5 for f in frames if f["phase"] == "PUSH"))
        self.assertTrue(any(f["speed"] > 0.5 for f in frames if f["phase"] == "PUSH"))
        self.assertTrue(
            any(f["replan"] and abs(f["speed"]) > 0.5 for f in frames if "replan" in f)
        )
        old, new = run["plans"]
        self.assertGreater(new["t"], old["t"])
        self.assertEqual(new["objects"], [run["closure"]])
        self.assertFalse(old["objects"])
        restart = next(f for f in frames if f["t"] == new["t"])
        self.assertTrue(restart["stopped"])
        self.assertEqual(new["start"][:3], restart["estimate"])
        self.assertLess(math.dist(new["start"][:2], restart["state"][:2]), 0.05)
        self.assertGreater(math.dist(old["start"][:2], new["start"][:2]), 6)
        for a, b in pairwise(frames):
            if "gap" not in b:
                continue
            objects = [run["closure"]] if b.get("replan") or b["wall"] else []
            gap = sweep(a["state"], b["state"], objects, (a["person"], b["person"]))
            self.assertAlmostEqual(gap[0], b["gap"][0], places=8)
            self.assertEqual(list(gap[1:]), b["gap"][1:])
            self.assertGreater(gap[0], 0)
        detected = [
            math.dist(h["position"], f["person"])
            for f in frames
            for h in f.get("vision", {}).get("hits", [])
            if h["score"] > 0
        ]
        self.assertGreater(len(detected), 3)
        self.assertLess(max(detected), 0.6)

    def test_recorded_visual_scores_advance_the_stop(self):
        # Replay recorded projections using the pose interpolated at the scan
        # time. Removing scores is a decision-level test, not a second drive.
        frames = read_run(ROOT / "detour")["frames"]

        def first_stop(with_rgb):
            watch = TailWatch.__new__(TailWatch)
            watch.tracker, watch.pending, watch.clear = Tracker(), set(), 0
            stops = []
            for a, b in pairwise(frames):
                if "vision" not in b:
                    continue
                recorded = b["vision"]
                hits = recorded["hits"] if with_rgb else []
                projected = recorded["points"], hits
                watch.fusion = SimpleNamespace(project=lambda *_, value=projected: value)
                pose = [(x + y) / 2 for x, y in zip(a["state"], b["state"])]
                signal = watch.update(pose, TAIL, None, None, [])
                if with_rgb:
                    self.assertEqual(signal["pending"], recorded["pending"])
                    self.assertEqual(signal["hold"], b["hold"])
                if signal["pending"]:
                    stops.append(b["t"])
            return stops[0]

        rgb, laser_only = first_stop(True), first_stop(False)
        self.assertAlmostEqual(rgb, 28.3)
        self.assertAlmostEqual(laser_only, 31.5)

    def test_a12_load_and_recovery(self):
        goal = Stand(160, 32, 0)
        failed = read_run(ROOT / "a12-load")
        current = read_run(ROOT / "a12")
        self.assertEqual(failed["obstacles"], current["obstacles"])
        self.assertEqual(
            [r[1:] for r in current["obstacles"]], [list(r[1:]) for r in apron("A12")]
        )
        self.assertEqual(verify(failed, goal), {"stop": "LOAD", "stopped": True})
        self.assertGreater(max(f["load"] for f in failed["frames"]), 72)
        self.assertEqual(failed["frames"][-1]["phase"], "PUSH")
        self.assertEqual(current["result"], "COMPLETE")
        metrics = verify(current, goal)
        self.assertLess(metrics["maxLoadKN"], 72)
        self.assertGreater(metrics["maxAngleDeg"], 15)
        self.assertGreater(metrics["actualGap"], 1.5)

    def test_right_angle_with_service_braking(self):
        goal = Stand(80, 100, math.pi / 2)
        for name in ("north-load", "north-stop"):
            failed = read_run(ROOT / name)
            self.assertEqual(verify(failed, goal), {"stop": "LOAD", "stopped": True})
            self.assertGreater(max(f["load"] for f in failed["frames"]), 72)
            self.assertEqual(failed["frames"][-1]["phase"], "PUSH")
        current = read_run(ROOT / "north90")
        metrics = verify(current, goal)
        self.assertLess(metrics["maxLoadKN"], 72)
        self.assertLess(metrics["headingErrorDeg"], 1.5)
        push = [f for f in current["frames"] if f["phase"] == "PUSH" and f["plan"]]
        self.assertTrue(all(abs(f["command"]) <= 0.8 for f in push))
        self.assertEqual(push[-1]["deceleration"], 0.4)

    @unittest.skipUnless(
        importlib.util.find_spec("cv2"), "requires OpenCV in the Gazebo image"
    )
    def test_raw_camera_and_laser(self):
        import cv2

        from simulation.airport.adapters.stand_world import CAM_X, FOV, TAG_X
        from simulation.airport.algorithms.stand_control import docking

        folder = ROOT / "detour"

        def rgb(name):
            return cv2.cvtColor(cv2.imread(str(folder / name)), cv2.COLOR_BGR2RGB)

        first = docking(rgb("approach.png"), FOV, CAM_X, TAG_X)
        self.assertAlmostEqual(first["gap"], 6.0, delta=0.25)
        aligned = docking(rgb("aligned.png"), FOV, CAM_X, TAG_X)
        self.assertLess(abs(aligned["gap"]), 0.003)
        self.assertIsNone(docking(rgb("../no_tag/approach.png"), FOV, CAM_X, TAG_X))
        shot = json.loads((folder / "worker.json").read_text())
        scan = shot["scan"]
        self.assertAlmostEqual(scan[0], shot["t"])
        scan[3] = [math.inf if d is None else d for d in scan[3]]
        worker = rgb(shot["image"])
        hits = TailWatch().update(shot["sensorPose"], TAIL, scan, worker, [])["hits"]
        best = max(hits, key=lambda h: h["score"])
        self.assertEqual(best["box"], shot["hit"]["box"])
        self.assertAlmostEqual(best["score"], shot["hit"]["score"], places=5)
        self.assertGreater(best["score"], 0)
        worker[:] = 0
        blank = TailWatch().update(shot["sensorPose"], TAIL, scan, worker, [])["hits"]
        self.assertTrue(blank)
        self.assertFalse(any(h["score"] > 0 for h in blank))

    def test_wrong_pose_cannot_pass(self):
        run = read_run(ROOT / "detour")
        goal = Stand(-95, -35, math.pi / 4)
        for key, delta in ((0, 1.0), (8, 0.1)):
            pose = run["plans"][-1]["steps"][-1][2]
            pose[key] += delta
            with self.assertRaisesRegex(ValueError, "planned endpoint mismatch"):
                verify(run, goal)
            pose[key] -= delta
        # Simulate consistent displacement of both measured bodies near arrival.
        for f in run["frames"]:
            for k in (0, 3, 6):
                f["state"][k] += min(1.0, max(0.0, (f["t"] - 155.0) / 10))
        with self.assertRaisesRegex(ValueError, "measured stand pose missed"):
            verify(run, goal)

    def test_current_controller_on_recorded_turns(self):
        from simulation.airport.algorithms.rtk import train_state
        from simulation.airport.algorithms.stand_control import Pilot
        from simulation.airport.algorithms.vehicle import OFFSET

        for name in ("detour", "mirror", "north90", "a12"):
            run = read_run(ROOT / name)
            goal = Stand(**run["goal"])
            version, steer = 0, 0.0
            for f in run["frames"]:
                if f["phase"] != "PUSH" or not f["plan"] or f["replan"]:
                    continue
                state = train_state(f["estimate"], f["angle"], OFFSET)
                if version != f["plan"]:
                    version = f["plan"]
                    plan = run["plans"][version - 1]
                    pilot = Pilot(state, goal, plan["objects"])
                    self.assertEqual(len(pilot.steps), len(plan["steps"]))
                command, steer = pilot.command(state, steer, f["stopped"], f["hold"])
                if f["warnings"]:
                    command = max(-1.0, min(1.0, command))
                self.assertAlmostEqual(command, f["command"], places=6)
                self.assertAlmostEqual(steer, f["steering"], places=6)

    def test_replay_and_independent_rejections(self):
        with TemporaryDirectory() as d:
            target = Path(d) / "all.html"
            report(ROOT, target)
            html = target.read_text()
            self.assertNotIn("__DATA__", html)
            self.assertIn("data:image/png;base64,", html)
            for name in CASES:
                self.assertIn(f'"{name}":{{"result"', html)
        run = read_run(ROOT / "detour")
        goal = Stand(-95, -35, math.pi / 4)
        run["plans"][1]["start"][0] += 1
        with self.assertRaisesRegex(ValueError, "stopped fix"):
            verify(run, goal)
        run["frames"][0]["load"] = 72.0
        with self.assertRaisesRegex(ValueError, "physical trip"):
            verify(run, goal)

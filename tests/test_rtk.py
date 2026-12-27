import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
from simulation.airport.application.verify import verify
import unittest
import xml.etree.ElementTree as ET

from simulation.airport.adapters.handling import stand
from simulation.airport.adapters.rtk import paired, sentence, SimulatedRTK
from simulation.airport.algorithms.rtk import Receiver, Survey, train_state
from simulation.airport.algorithms.tracking import Crossing, Track, Tracker
from simulation.airport.application.rtk_check import audit


class Fixes(unittest.TestCase):
    def setUp(self):
        self.gga = (
            "GPGGA,235959.900,3100.00000,N,11800.00000,E,4,12,0.7,10,M,0,M,0.5,0001"
        )
        self.hdt = sentence("GNHDT,0.0,T")

    def test_known_survey_lever_arm_and_midnight(self):
        rx = Receiver()
        x, y, a = rx.fix(sentence(self.gga), self.hdt, 1.0, 1.0, 1.0)
        self.assertAlmostEqual(x, 0.15)
        self.assertAlmostEqual(y, -2.8)
        self.assertAlmostEqual(a, math.pi / 2)
        state = train_state((x, y, a), 30, 1.64)
        self.assertAlmostEqual(state[7], -4.44)
        self.assertAlmostEqual(state[8], math.pi / 3)
        self.assertEqual(
            rx.fix(
                sentence(self.gga.replace("235959.900", "000000.000")),
                self.hdt,
                1.1,
                1.1,
                1.1,
            ),
            (x, y, a),
        )

    def test_reject_on_start(self):
        for old, new in [
            (",4,", ",5,"),
            (",12,", ",7,"),
            (",0.7,", ",2.1,"),
            (",0.5,", ",,"),
            (",0.5,", ",2.1,"),
            ("3100", "3161"),
            ("235959", "250000"),
            ("11800", "11900"),
        ]:
            rx = Receiver()
            with self.subTest(new=new), self.assertRaises(ValueError):
                rx.fix(sentence(self.gga.replace(old, new)), self.hdt, 1.0, 1.0, 1.0)
            self.assertIsNone(rx.last)
        for heading in ["GNHDT,nan,T", "GNHDT,360,T", "GNHDT,0,M", "GNRMC,0,T"]:
            with self.assertRaises(ValueError):
                Receiver().fix(sentence(self.gga), sentence(heading), 1.0, 1.0, 1.0)

    def test_time_and_checksum(self):
        rx = Receiver()
        gga = sentence(self.gga)
        for t, h, now in [
            (1.0, 1.0, 1.31),
            (1.0, 1.06, 1.08),
            (1.0, 1.0, 0.9),
            (math.nan, 1.0, 1.0),
        ]:
            with self.assertRaisesRegex(ValueError, "STALE"):
                rx.fix(gga, self.hdt, t, h, now)
        with self.assertRaises(ValueError):
            rx.fix(gga[:-2] + "ZZ", self.hdt, 1.0, 1.0, 1.0)
        rx.fix(gga, self.hdt, 1.0, 1.0, 1.0)
        with self.assertRaisesRegex(ValueError, "SEQUENCE"):
            rx.fix(gga, self.hdt, 1.1, 1.1, 1.1)

    def test_jump_and_heading_wrap(self):
        survey = Survey(-35, -120, 1.0, -0.4, 2.0)
        source = SimulatedRTK(survey)
        rx = Receiver(survey)
        for t, a in [(1.0, 3.14), (1.1, -3.14)]:
            p = rx.fix(*source.sample(t, (4, 2, a)), t, t, t)
            self.assertLess(math.dist(p[:2], (4, 2)), 0.04)
        for p in [(10, 2, 3.14), (4, 2, 0.5)]:
            with self.assertRaisesRegex(ValueError, "JUMP"):
                rx.fix(*source.sample(1.2, p), 1.2, 1.2, 1.2)
        self.assertEqual(rx.last[0], 1.1)

    def test_evidence_rejects_substituted_pose_and_bad_command(self):
        with TemporaryDirectory() as directory:
            path = Path(directory)
            source = SimulatedRTK()
            rx = Receiver()
            messages = []
            for t in (0.4, 0.5, 0.6):
                gga, hdt = source.sample(t, (0, 0, 0), floating=t == 0.6)
                record = dict(gga=gga, hdt=hdt, stamp=t, heading_stamp=t, now=t)
                messages.append(json.dumps(record))
                if t < 0.6:
                    pose = rx.fix(**record)
            (path / "rtk.jsonl").write_text("\n".join(messages))
            (path / "capture.json").write_text(
                json.dumps([dict(phase="LOCKED", wheels=0.18)])
            )
            start = dict(time=0, fix=list(pose), v=0, truth=0, load=1)
            stop = dict(
                time=0.2, v=0, truth=0, load=1, fix=None, rtkReason="NOT_FIXED", trip="RTK", command=0
            )
            data = dict(case="rtk_loss", result="RTK", frames=[start, stop], commands=1,
                        peakKN=1, maxAngle=0)
            verify(path, data)
            stop["command"] = 1
            with self.assertRaisesRegex(ValueError, "motion"):
                verify(path, data)
            stop["command"] = 0
            start["fix"] = [0, 0, 0]
            with self.assertRaisesRegex(ValueError, "position"):
                verify(path, data)

    def test_stream(self):
        gga = sentence(self.gga)
        items = list(paired([(1.0, self.hdt), (1.01, "$GPRMC"), (1.02, gga)]))
        self.assertEqual(len(list(audit(map(json.dumps, items), Survey()))), 1)
        for lines in [[(1.0, gga)], [(1.0, gga), (1.1, gga)]]:
            with self.assertRaisesRegex(ValueError, "UNPAIRED"):
                list(paired(lines))
        for lines in [[], ["{}"], ["not json"]]:
            with self.assertRaises(ValueError):
                list(audit(lines, Survey()))


class Operations(unittest.TestCase):
    def test_two_workers_and_lost_track(self):
        tracks = Tracker()
        crossing = Crossing()
        initial = tracks.update([(14, 21.9), (18, 19.9)])
        self.assertTrue(crossing.update(initial, 0, 0))
        self.assertEqual(crossing.pending, {1, 2})
        second = tracks.update([(18, 20.2), (14, 22.2)])
        self.assertTrue(crossing.update(second, 0, 0))
        self.assertEqual(crossing.pending, {2})
        self.assertGreater(second[1].vy, 0)
        for _ in range(6):
            self.assertTrue(crossing.update(tracks.update([]), 0, 0))
        self.assertTrue(crossing.update([Track(3, 18, 23)], 0, 0))

    def test_missing_observation_cannot_release(self):
        tracker = Tracker()
        crossing = Crossing()
        for pts in [[(10, 21.5)], [(10, 21.95)], []]:
            self.assertTrue(crossing.update(tracker.update(pts), 0, 0))
        self.assertFalse(crossing.update(tracker.update([(10, 22.5)]), 0, 0))

    def test_bench_has_independent_load(self):
        for loaded in (True, False):
            xml, start = stand(loaded)
            scene = ET.fromstring(xml)
            self.assertEqual(len(scene.findall(".//joint[@type='prismatic']")), 5)
            self.assertEqual(
                len(scene.findall(".//model[@name='nose']/link/collision")), 2
            )
            self.assertEqual(start["wheels"], 0.18 if loaded else 0)

    def test_behavior_tree(self):
        sequence = ET.parse(
            Path(__file__).resolve().parents[1]
            / "simulation/airport/application/tow.xml"
        ).find(".//Sequence")
        self.assertEqual([c.tag for c in sequence], ["ComputePathToPose", "FollowPath"])
        self.assertEqual(sequence[0].get("path"), sequence[1].get("path"))
        self.assertEqual(sequence[1].get("controller_id"), "Tow")

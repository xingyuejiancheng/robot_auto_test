"""No ROS installation required. All calibrations below are synthetic."""

import json
import math
import unittest
from types import SimpleNamespace as Msg
from unittest.mock import Mock

from simulation.airport.application.profile import CONFIG, SIM, load, validate
from simulation.airport.application.cycle import Cycle, Frame
from simulation.airport.application.shadow import Observer
from simulation.airport.adapters.rtk import SimulatedRTK
from simulation.airport.adapters.sensors import seconds
from simulation.airport.algorithms.perception import cloud, projection
from simulation.airport.application.metrics import summarize
from simulation.airport.algorithms.vehicle import wheel_targets


def fixture():
    profile = json.loads((CONFIG / "real.example.json").read_text())
    sim = load(SIM, "sim")
    profile.update(survey=sim["survey"], limits=sim["limits"])
    profile["calibration"].update(
        laser=dict(x=1.0, y=2.0, yaw=math.pi / 2, min_range=0.1, max_range=20.0),
        camera=dict(
            x=0.0,
            y=0.0,
            yaw=0.0,
            height=1.0,
            width_px=64,
            height_px=32,
            fx=40.0,
            fy=40.0,
            cx=32.0,
            cy=16.0,
        ),
        joint_zero_rad=0.1,
        joint_sign=-1,
        speed_scale=2.0,
        load_zero_x_n=100.0,
        load_zero_y_n=200.0,
    )
    return validate(profile, "real")


def header(frame, ns=0):
    return Msg(header=Msg(frame_id=frame, stamp=Msg(sec=1, nanosec=ns)))


def sensors(now=1.0, floating=False):
    gga, hdt = SimulatedRTK().sample(now, (0.0, 0.0, 0.0), floating)
    rtk = Msg(
        data=json.dumps(
            dict(gga=gga, hdt=hdt, heading_fixed=True, stamp=now, heading_stamp=now)
        )
    )
    laser = header("laser")
    laser.angle_min, laser.angle_increment = 0.0, 0.03
    laser.ranges, laser.range_min, laser.range_max = [4.0] * 6, 0.1, 25.0
    camera = header("camera_optical")
    camera.width, camera.height, camera.encoding = 64, 32, "bgr8"
    camera.step = 194
    camera.data = (bytes([10, 20, 30]) * 64 + b"xx") * 32
    joint = header("")
    joint.name, joint.position = ["other", "nose"], [1.0, 0.12]
    speed = header("odom")
    speed.child_frame_id = "base_link"
    speed.twist = Msg(twist=Msg(linear=Msg(x=0.2)))
    load_msg = header("cradle")
    load_msg.wrench = Msg(force=Msg(x=3100.0, y=4200.0))
    return dict(
        rtk=rtk, laser=laser, camera=camera, joint=joint, speed=speed, load=load_msg
    )


class Platform(unittest.TestCase):
    def test_steering_split(self):
        self.assertEqual(wheel_targets(1.0, 0.0, radius=0.5), ((2.0, 0.0), (2.0, 0.0)))
        left, right = wheel_targets(1.0, 0.2)
        self.assertLess(left[0], right[0])
        self.assertGreater(left[1], right[1])
        self.assertEqual(wheel_targets(1.0, -0.2)[0], (right[0], -right[1]))
        with self.assertRaises(ValueError):
            wheel_targets(1.0, math.nan)

    def test_profile(self):
        with self.assertRaises(ValueError):
            load(SIM, "real")
        with self.assertRaises(ValueError):
            load(CONFIG / "real.example.json", "real")
        for group, key, bad in [
            ("timing", "state_age", 1),
            ("calibration", "joint_sign", 0),
            ("survey", "lat", None),
            ("limits", "loads_kn", [3, 2]),
            ("limits", "speed", True),
            ("limits", "latency", math.nan),
            ("topics", "speed", "/scan"),
            ("topics", "extra", "/extra"),
        ]:
            p = fixture()
            p[group][key] = bad
            with self.subTest(key=key), self.assertRaises(ValueError):
                validate(p, "real")

    def test_calibration(self):
        c = fixture()["calibration"]
        pts = cloud((0.0, 0.0, 0.0), (1.0, 0.0, 0.01, [3.0, 30.0]), c["laser"])
        self.assertEqual(len(pts), 1)
        self.assertAlmostEqual(pts[0][0], 1.0)
        self.assertAlmostEqual(pts[0][1], 5.0)
        self.assertEqual(
            projection((32, 64), (0.0, 0.0, 0.0), (10.0, 0.0), c["camera"]),
            [29, 12, 35, 20],
        )

    def test_control_and_latches(self):
        for fault, expected in [
            ({"rgb": None}, "SENSOR"),
            ({"fix": None}, "RTK"),
            ({"peak_kn": 80}, "LOAD"),
            ({"angle_deg": -35}, "ANGLE"),
        ]:
            fusion, nav = Mock(), Mock()
            fusion.project.return_value = ([], [])
            nav.control.return_value = (2.0, 0.05, False)
            profile = load(SIM, "sim")
            cycle = Cycle(profile, fusion, [], (160.0, 32.0), nav)

            def sample(t, **kwargs):
                values = dict(
                    now=t,
                    fix=(0, 0, 0),
                    scan_pose=(0, 0, 0),
                    scan=(t, 0, 0, []),
                    rgb=(t, object()),
                    load_stamp=t,
                    angle_deg=16.0,
                    peak_kn=0.0,
                    speed=0.0,
                )
                return Frame(**{**values, **kwargs})

            self.assertEqual(cycle.step(sample(1.0)).target, 1.45)
            self.assertEqual(cycle.step(sample(1.2, **fault)).target, 0.0)
            self.assertEqual(cycle.step(sample(1.4)).target, 0.0)
            self.assertEqual(cycle.guard.trip, expected)
            self.assertEqual(nav.control.call_count, 1)

    def test_invalid_heading_and_frames(self):
        for key in ("rtk", "joint", "laser", "load", "speed"):
            observer = Observer(fixture(), Mock())
            msg = sensors()[key]
            if key == "rtk":
                msg.data = msg.data.replace("true", "false")
            elif key == "joint":
                msg.position = []
            elif key == "speed":
                msg.child_frame_id = "wrong"
            else:
                msg.header.frame_id = "wrong"
            observer.receive(key, msg, 1.0)
            self.assertEqual(observer.poll(1.0)["status"], "LATCHED")

    def test_timestamps_and_wheel_diagnostic(self):
        msg = header("laser", 700000000)
        self.assertEqual(seconds(msg), 340 * 0.005)
        observer = Observer(fixture(), Mock())
        wheel = header("optical")
        wheel.VALID, wheel.state, wheel.angle_deg = 1, 1, 12.0
        observer.receive("wheel_estimate", wheel, 1.0)
        self.assertEqual(observer.sensors.wheel, (1.0, 12.0))
        wheel.state = 3
        observer.receive("wheel_estimate", wheel, 1.0)
        self.assertIsNone(observer.sensors.wheel)
        self.assertFalse(hasattr(observer.sensors, "angle"))
        joint = sensors()["joint"]
        observer.receive("joint", joint, 1.0)
        observer.receive("joint", joint, 1.1)
        self.assertIn("STAMP", observer.reason)
        observer = Observer(fixture(), Mock())
        observer.receive("joint", joint, 0.99)
        self.assertEqual(observer.guard.trip, "SENSOR")

    def test_controller_failure_never_reaches_target(self):
        fusion, nav = Mock(), Mock()
        fusion.project.return_value = ([], [])
        nav.control.return_value = (1.0, math.nan, False)
        cycle = Cycle(load(SIM, "sim"), fusion, [], (160.0, 32.0), nav)
        f = Frame(
            1.0,
            (0.0, 0.0, 0.0),
            (0.0, 0.0, 0.0),
            (1.0, 0.0, 0.01, []),
            (1.0, object()),
            1.0,
            0.0,
            0.0,
            0.0,
        )
        result = cycle.step(f)
        self.assertEqual(
            (result.command, result.steering, result.target), (0.0, 0.0, 0.0)
        )
        self.assertEqual(cycle.guard.trip, "CONTROL")

    def test_invalid_rtk_and_missing_survey(self):
        observer = Observer(fixture(), Mock())
        observer.receive("rtk", sensors(floating=True)["rtk"], 1.0)
        self.assertIn("NOT_FIXED", observer.reason)
        profile = load(SIM, "sim")
        del profile["survey"]["heading_bias"]
        with self.assertRaises(ValueError):
            validate(profile, "sim")

    def test_peak_and_silence(self):
        observer = Observer(fixture(), Mock())
        force = sensors()["load"]
        force.wrench.force.x = 80000.0
        observer.receive("load", force, 1.0)
        force.header.stamp.nanosec = 10000000
        force.wrench.force.x = 100.0
        observer.receive("load", force, 1.01)
        self.assertGreaterEqual(observer.sensors.peak, 80.0)
        self.assertEqual(observer.poll(1.01)["trip"], "LOAD")
        observer = Observer(fixture(), Mock())
        self.assertEqual(observer.poll(1.0)["status"], "WAITING")
        self.assertEqual(observer.poll(6.1)["status"], "LATCHED")

    def test_real_pipeline(self):
        try:
            import numpy
            import cv2
        except ImportError:
            self.skipTest("OpenCV and numpy required")
        from simulation.airport.algorithms.perception import Fusion

        profile = fixture()
        for skew in (0, 30000000):
            observer = Observer(profile, Fusion(profile["calibration"]))
            msgs = sensors()
            msgs["camera"].header.stamp.nanosec = skew
            for key, msg in msgs.items():
                observer.receive(key, msg, 1.04)
            row = observer.poll(1.04)
            if skew:
                self.assertEqual(row["status"], "WAITING")
                continue
            self.assertEqual(row["status"], "OBSERVING")
            self.assertEqual(row["mode"], "READ_ONLY")
            self.assertAlmostEqual(row["angle_deg"], -math.degrees(0.02))
            self.assertEqual(row["speed_mps"], 0.4)
            self.assertEqual(row["peak_kn"], 5.0)
            self.assertEqual(
                observer.sensors.images[-1][1][1, 0].tolist(), [30, 20, 10]
            )
            self.assertEqual(len(row["tracks"]), 1)
            self.assertIsNone(observer.poll(1.05))
            self.assertEqual(observer.poll(1.3)["status"], "LATCHED")
            stats = summarize([row, observer.poll(1.32)])
            self.assertEqual(stats["pairs"], 1)
            self.assertEqual(stats["first_trip"]["trip"], "SENSOR")
            self.assertAlmostEqual(stats["metrics"]["camera_age_ms"]["p99"], 40)
            json.dumps(row, allow_nan=False)

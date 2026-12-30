"""CPU regressions for the tow workbench. No Docker or ROS imports."""

import json
import math
from unittest import TestCase
from unittest.mock import patch

from simulation.airport.algorithms import freeplan as planner
from simulation.airport.algorithms.planning import move, sweep
from simulation.airport.algorithms.vehicle import BASE, OFFSET


def pose(frame):
    x, y = frame["x"], frame["y"]
    a, b = math.radians(frame["yaw"]), math.radians(frame["airYaw"])
    hitch = x - OFFSET * math.cos(a), y - OFFSET * math.sin(a)
    return (x, y, a, *hitch, a, *hitch, b)


def box(rect):
    return ("test", rect["x"], rect["y"], rect["w"], rect["h"])


class FreePlan(TestCase):
    def replay(self, cfg, outcome="arrived"):
        trace = planner.simulate(cfg)
        self.assertEqual(trace["outcome"], outcome, trace["events"])
        json.dumps(trace, allow_nan=False)
        frames = trace["frames"]
        self.assertEqual(frames[0]["t"], 0)
        self.assertEqual(frames[0]["speed"], 0)
        self.assertEqual(frames[-1]["speed"], 0)
        self.assertLessEqual(len(frames), planner.MAX_FRAMES)
        active = [box(b) for b in cfg.get("obstacles", [])]
        for i, frame in enumerate(frames):
            state = pose(frame)
            self.assertLess(abs(frame["yaw"] - frame["airYaw"]), 32)
            self.assertGreaterEqual(frame["speed"], 0)
            self.assertLessEqual(frame["speed"], 2)
            if i:
                prev = frames[i - 1]
                last = pose(prev)
                dt = frame["t"] - prev["t"]
                ds = math.dist(state[:2], last[:2])
                self.assertGreater(dt, 0)
                self.assertLessEqual(dt, 1.5)
                self.assertAlmostEqual(ds, dt * (prev["speed"] + frame["speed"]) / 2, places=7)
                self.assertLessEqual(abs(frame["speed"] - prev["speed"]), dt + 1e-8)
                if frame["plan"] != prev["plan"]:
                    self.assertEqual(state, last)
                    self.assertEqual(prev["speed"], 0)
                    self.assertEqual(frame["speed"], 0)
                if ds > 1e-9:
                    steering = math.atan(BASE * (state[2] - last[2]) / ds)
                    predicted = move(last, ds, steering)
                    self.assertLess(math.dist(predicted, state), 1e-7)
                if active:
                    gap = sweep(last, state, active)[0]
                    self.assertGreaterEqual(gap + 1e-8, cfg.get("margin", 1.5))
            for event in trace["events"]:
                if event["kind"] == "change" and event["t"] == frame["t"]:
                    active.append(box(cfg["changes"][event["index"]]))
        if outcome == "arrived":
            last = frames[-1]
            self.assertAlmostEqual(last["x"], cfg["goal"][0], places=5)
            self.assertAlmostEqual(last["y"], cfg["goal"][1], places=5)
            self.assertAlmostEqual(math.remainder(last["yaw"] - cfg["goal"][2], 360), 0, places=5)
        return trace

    def test_arbitrary_poses_and_yaw_wrap(self):
        for start, goal in [
            ([-18, -50, -20], [75, 105, 80]),
            ([60, 25, 170], [-120, 15, -145]),
            ([0, 0, 0], [-140, 0, 0]),
            ([0, 0, 0], [0.1, 0, 0]),
        ]:
            with self.subTest(goal=goal):
                self.replay(dict(start=start, goal=goal))
        self.replay(planner.PRESETS["nominal"])

    def test_short_path_and_obstacle_at_zero(self):
        changes = [dict(x=50, y=35, w=1, h=1, at=0)]
        for length in [1e-6, .45, .99]:
            trace = self.replay(dict(start=[0, 0, 360], goal=[length, 0, -360], changes=changes))
            self.assertGreater(max(f["speed"] for f in trace["frames"]), 0)
            self.assertEqual(trace["events"][1]["kind"], "change")
            self.assertEqual(trace["events"][1]["t"], 0)
        self.replay(dict(start=[1, 1, 359.999999], goal=[1.4, 1, -359.999999]))
        rest = dict(start=[0, 0, 0], goal=[0, 0, 0], changes=changes)
        self.assertEqual(len(self.replay(rest)["frames"]), 1)
        changes[0].update(x=0, y=0)
        self.assertEqual(planner.simulate(rest)["outcome"], "unsafe")

    def test_static_wing_and_terminal_block(self):
        cfg = dict(start=[0, 0, 0], goal=[200, 0, 0])
        # Tug can drive straight past this box. The aircraft wing cannot.
        bypass = self.replay(dict(cfg, obstacles=[dict(x=90, y=15, w=3, h=3)]))
        self.assertGreater(max(abs(f["y"]) for f in bypass["frames"]), 4)
        invalid = dict(cfg, obstacles=[dict(x=-16, y=15, w=1, h=1)])
        self.assertEqual(planner.simulate(invalid)["outcome"], "invalid")
        closed = self.replay(dict(cfg, obstacles=[dict(x=200, y=0, w=2, h=2)]), "blocked")
        self.assertEqual(len(closed["frames"]), 1)

    def test_detour_from_measured_stop_changes_trajectory(self):
        trace = self.replay(planner.PRESETS["detour"])
        self.assertEqual([event["kind"] for event in trace["events"]],
                         ["start", "change", "stop", "replan", "arrived"])
        self.assertGreater(max(abs(f["y"]) for f in trace["frames"]), 20)
        stops = [f for f in trace["frames"] if not f["speed"]]
        self.assertEqual([f["plan"] for f in stops], [1, 1, 2, 2])
        self.assertGreater(stops[1]["x"], 25)
        self.assertLess(stops[1]["x"], 55)

    def test_brake_with_partial_last_step(self):
        # Regression from seed 42: advancing a full grid cell here used to
        # turn the 0.04 m/s last sample into a 25-second crawl.
        cfg = dict(planner.PRESETS["detour"], goal=[196, 0, 8.366], obstacles=[])
        trace = self.replay(cfg)
        changed, stopped = trace["events"][1:3]
        self.assertAlmostEqual(stopped["t"] - changed["t"], 2.0)

    def test_multiple_updates_keep_original_indices(self):
        cfg = planner.PRESETS["detour"]
        updates = [dict(x=172, y=48, w=9, h=11, at=.6)] + cfg["changes"]
        trace = self.replay(dict(cfg, changes=updates))
        self.assertEqual([e["index"] for e in trace["events"] if e["kind"] == "change"], [1, 0])
        self.assertEqual(trace["frames"][-1]["plan"], 3)

    def test_braking_corridor_and_immediate_intrusion_fail_closed(self):
        cfg = planner.PRESETS["detour"]
        for at in (.50, .54):
            fault = dict(cfg, changes=[dict(cfg["changes"][0], at=at)])
            trace = planner.simulate(fault)
            self.assertEqual(trace["outcome"], "unsafe")
            self.assertFalse(any(e["kind"] == "replan" for e in trace["events"]))
            with self.assertRaises(ValueError):
                planner.as_nav_paths(trace)

    def test_no_solution_and_search_budget(self):
        trace = self.replay(planner.PRESETS["blocked"], "blocked")
        self.assertGreater(trace["frames"][-1]["x"], 0)
        self.assertFalse(any(e["kind"] == "replan" for e in trace["events"]))
        with patch.object(planner, "SEARCH_BUDGET", 1):
            self.assertEqual(planner.simulate(planner.PRESETS["nominal"])["outcome"], "timeout")

    def test_input_validation(self):
        cfg = planner.PRESETS["nominal"]
        for bad in [None, {}, dict(cfg, margin=True), dict(cfg, margin=math.inf),
                    dict(cfg, goal=[math.nan, 0, 0]), dict(cfg, start=[1, 2]),
                    dict(cfg, changes=[dict(x=3, y=0, w=3, h=3, at=1)]),
                    dict(cfg, obstacles=[dict(x=3, y=2, w=0, h=4)]),
                    dict(cfg, obstacles=cfg["obstacles"] * 11)]:
            with self.subTest(bad=bad):
                with self.assertRaises(ValueError):
                    planner.sanitize(bad)
                self.assertEqual(planner.simulate(bad)["outcome"], "invalid")

    def test_replay_export(self):
        trace = planner.simulate(planner.PRESETS["detour"])
        messages = planner.as_nav_paths(trace, "odom")
        self.assertEqual(len(messages), 2)
        self.assertEqual(sum(len(p["poses"]) for p in messages), len(trace["frames"]))
        for msg in messages:
            self.assertEqual(msg["header"]["frame_id"], "odom")
            for pose_msg in msg["poses"]:
                self.assertLess(pose_msg["header"]["stamp"]["nanosec"], 10**9)
                quat = pose_msg["pose"]["orientation"]
                self.assertAlmostEqual(math.hypot(quat["z"], quat["w"]), 1.0)

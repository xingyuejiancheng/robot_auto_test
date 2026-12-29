import json
import unittest
from pathlib import Path
from unittest.mock import patch
from simulation.airport.application.route import simulate
from simulation.airport.algorithms.planning import sweep
from simulation.airport.algorithms.routing import Stand

CASES = json.loads(Path("simulation/airport/routes.json").read_text())


class Routes(unittest.TestCase):
    def test_closure(self):
        request = CASES["detour"]
        run = simulate(**request)
        old, new = run["plans"]
        self.assertEqual(run["result"], "ARRIVED")
        self.assertEqual(old["goal"], new["goal"])
        self.assertEqual(new["goal"], dict(x=200, y=0, yaw=0))
        self.assertEqual(old["states"][30], new["states"][0])
        self.assertTrue(Stand(*request["target"]).matches(run["final"]))
        obstacle = request["events"][0]["add"]

        def gap(states):
            return min(sweep(a, b, [obstacle])[0] for a, b in zip(states, states[1:]))

        self.assertLess(gap(old["states"]), 0)
        self.assertGreater(gap(new["states"]), 1.49)
        self.assertGreater(gap([r[2] for r in run["trace"][30:]]), 1.49)

    def test_no_route(self):
        request = dict(CASES["blocked"])
        request.pop("expected")
        run = simulate(**request)
        self.assertEqual(run["result"], "BLOCKED")
        self.assertEqual(run["speed"], 0)
        self.assertEqual(run["final"][0], 15)
        self.assertEqual(len(run["plans"][1]["states"]), 1)

    def test_resume(self):
        run = simulate(**CASES["crossing"])
        self.assertEqual(len(run["plans"]), 1)
        self.assertEqual(run["result"], "ARRIVED")
        self.assertEqual([r[3] for r in run["trace"][30:34]], [0]*4)
        self.assertGreater(run["trace"][34][3], 0)

    def test_wrong_endpoint(self):
        with patch("simulation.airport.application.route.search",
                   return_value=[(1., 0., (1., 0., 0.))]):
            for target in ((2., 0., 0.), (1., 0., .05)):
                self.assertEqual(simulate((0., 0., 0.), target)["result"], "MISSED")

    def test_pedestrian_track_loss(self):
        run = simulate(**CASES["pedestrian"])
        self.assertEqual(run["result"], "ARRIVED")
        self.assertEqual(len(run["plans"]), 1)
        for _, reason, state, speed in run["trace"][30:33]:
            self.assertEqual((reason, state[0], speed), ("PEDESTRIAN", 15., 0.))
        self.assertGreater(run["trace"][33][3], 0)


class SignedRoutes(unittest.TestCase):
    def test_signed_routes(self):
        cases = json.loads(Path("simulation/airport/signed_routes.json").read_text())
        for name, request in cases.items():
            with self.subTest(name=name):
                expected = request.pop("expected", "ARRIVED")
                run = simulate(**request)
                self.assertEqual(run["result"], expected)
                self.assertEqual(run["speed"], 0)
                goal = Stand(*request["target"])
                self.assertEqual(goal.matches(run["final"]), expected == "ARRIVED")
                if name in ("offset", "opposite"):
                    self.assertTrue(any(r[1] == "SHIFT" and r[3] == 0 for r in run["trace"]))
                if name.startswith("reverse"):
                    self.assertLess(run["trace"][0][3], 0)
                if "events" in request:
                    old, new = run["plans"]
                    self.assertEqual(old["goal"], new["goal"])
                    self.assertEqual(old["states"][new["step"]], new["states"][0])
                    if expected == "BLOCKED":
                        self.assertEqual(len(new["states"]), 1)
                        continue
                    for plan, clear in ((old, False), (new, True)):
                        states = plan["states"]
                        gap = min(sweep(a, b, new["objects"])[0]
                                  for a, b in zip(states, states[1:]))
                        if clear:
                            self.assertGreaterEqual(gap, 1.5)
                        else:
                            self.assertLess(gap, 0)

    def test_mppi_feedback(self):
        from simulation.airport.algorithms.pushback import (
            AUTO_CASE, AUTO_TARGET, Controller, initial, mission_route, move, STEP_M,
        )
        legs, goal = mission_route(AUTO_CASE)
        self.assertEqual(goal[:3], AUTO_TARGET)
        self.assertEqual({d for d, _ in legs}, {-1, 1})
        state, controller, steer = initial(AUTO_CASE), Controller(), 0.
        for direction, path in legs:
            for i in range(len(path)-1):
                steer, _ = controller.solve(state, path, i, direction, steer)
                self.assertIsNotNone(steer)
                state = move(state, direction*STEP_M, steer)
        print("MPPI ideal signed distance feedback", state, "requested", AUTO_TARGET)
        self.assertTrue(Stand(*AUTO_TARGET).matches(state))

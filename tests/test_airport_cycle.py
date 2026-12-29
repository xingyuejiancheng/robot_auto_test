import importlib.util
import unittest


@unittest.skipUnless(importlib.util.find_spec("mujoco"), "install simulation/airport/cycle.txt")
class Cycle(unittest.TestCase):
    def trial(self, **kwargs):
        from simulation.airport.application.cycle import simulate
        return simulate(**kwargs)

    def test_continuity_and_support_transfer(self):
        for gap, distance in ((8., 12.), (4., 6.)):
            run = self.trial(gap=gap, distance=distance)
            self.assertEqual(run["result"], "COMPLETE")
            self.assertEqual([e[1] for e in run["transitions"]],
                             "APPROACH CLAMP LIFT PUSH LOWER OPEN RETREAT".split())
            frames = run["trace"]
            self.assertAlmostEqual(frames[0]["cup"], gap)
            for a, b in zip(frames, frames[1:]):
                dt = b["t"]-a["t"]
                self.assertGreater(dt, 0)
                self.assertLessEqual(dt, .101)
                for key in ("nose", "cup", "z"):
                    self.assertLess(abs(b[key]-a[key]), 1.2*dt)
            for frame in frames:
                if frame["phase"] == "PUSH":
                    self.assertEqual(frame["supported"], ["left", "right"])
                    self.assertFalse(frame["grounded"])
                    self.assertAlmostEqual(frame["z"], .51, delta=.012)
                    self.assertLess(abs(frame["cup"]-frame["nose"]), .03)
                if frame["phase"] == "RETREAT":
                    self.assertEqual(frame["grounded"], ["left", "right"])
                    self.assertFalse(frame["supported"])
                    self.assertLess(max(frame["q"][4:]), .005)
                    self.assertAlmostEqual(frame["nose"], -distance, delta=.04)
            last = frames[-1]
            self.assertGreater(last["cup"]-last["nose"], 7.95)
            self.assertEqual(last["speed"], 0.)
            self.assertLess(max(map(abs, last["v"])), .008)

    def test_interlocks(self):
        for fault, forbidden in (("jam", "LIFT"), ("stuck", "RETREAT")):
            run = self.trial(fault=fault)
            self.assertEqual(run["result"], "JAW_FAULT")
            self.assertNotIn(forbidden, [x["phase"] for x in run["trace"]])
            self.assertEqual(run["trace"][-1]["speed"], 0.)

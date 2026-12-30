import io
from contextlib import redirect_stdout, redirect_stderr
from copy import deepcopy
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from workbench import explore, triage
from workbench.core import PRESETS, run_case, scenario


def checked(cfg, passed=True, name="目标到位"):
    return dict(
        config=cfg, expected="arrived", outcome="arrived" if passed else "blocked",
        passed=passed, source="simulation", version="mock-1",
        checks=[dict(name=name, passed=passed)], events=[], frames=[],
    )


class Exploration(unittest.TestCase):
    def test_reproducible_trials_and_preserved_failure_class(self):
        base = deepcopy(PRESETS["detour"])
        baseline = deepcopy(base)
        seen = []

        def runner(cfg):
            seen.append(deepcopy(cfg))
            # Removing all changes gives a different failure, not an equivalent one.
            return checked(cfg, False, "目标到位" if cfg["changes"] else "净距不足")

        first = explore.explore(base, "arrived", 42, 4, runner)
        sequence = list(seen)
        seen.clear()
        self.assertEqual(first, explore.explore(base, "arrived", 42, 4, runner))
        self.assertEqual(sequence, seen)
        self.assertEqual(base, baseline)
        self.assertEqual(first["first_index"], 1)
        self.assertEqual(first["failures"], 4)
        self.assertLessEqual(first["shrink_trials"], 8)
        self.assertEqual(len(seen), first["trials"] + first["shrink_trials"])
        self.assertEqual(first["minimized"]["obstacles"], [])
        self.assertTrue(first["minimized"]["changes"])
        self.assertTrue(explore.replay(first, runner)["replay"]["sameFailure"])
        self.assertFalse(explore.replay(first, checked)["replay"]["sameFailure"])

    def test_no_failure_is_not_a_counterexample(self):
        result = explore.explore(PRESETS["nominal"], "arrived", 5, 4, checked)
        self.assertTrue(result["complete"])
        self.assertIsNone(result["first"])
        self.assertIsNone(result["minimized"])
        self.assertEqual(result["shrink_trials"], 0)
        with self.assertRaises(ValueError):
            explore.replay(result, checked)

    def test_trial_limits_are_enforced_before_run(self):
        for seed, count in [(0, 0), (1, 13), (True, 4), (-1, 1), (2**32, 1), (1, 2.5)]:
            with self.subTest(seed=seed, count=count), self.assertRaises(ValueError):
                explore.explore(PRESETS["nominal"], "arrived", seed, count, self.fail)
        with patch("workbench.explore.monotonic", side_effect=[0, 1, 14]):
            r = explore.explore(PRESETS["nominal"], "arrived", 42, 2, checked)
        self.assertTrue(r["exhausted"])
        self.assertFalse(r["complete"])
        self.assertEqual(r["trials"], 1)

    def test_shrink_budget_and_full_input_lists(self):
        cfg = deepcopy(PRESETS["detour"])
        cfg["changes"] *= 5
        cfg["obstacles"] *= 16

        def runner(c):
            scenario(c)
            return checked(c, len(c["changes"]) < 5)

        result = explore.explore(cfg, "arrived", 123, 12, runner)
        self.assertTrue(result["exhausted"])
        self.assertEqual(result["shrink_trials"], 8)
        self.assertEqual(result["trials"], 12)

    def test_local_bracket_is_not_a_global_threshold(self):
        def runner(cfg):
            at = cfg["changes"][0]["at"]
            return checked(cfg, at < .4 or at > .72)

        cfg = PRESETS["detour"]
        with self.assertRaisesRegex(ValueError, "两端判定相同"):
            explore.bracket(cfg, "arrived", .1, .9, runner)
        for low, high, boundary in [(.1, .6, .4), (.6, .9, .72)]:
            r = explore.bracket(cfg, "arrived", low, high, runner)
            self.assertEqual(len(r["samples"]), 10)
            self.assertLessEqual(r["lower"]["at"], boundary)
            self.assertGreaterEqual(r["upper"]["at"], boundary)
            self.assertTrue(runner(r["passing"])["passed"])
            self.assertTrue(explore.replay(r, runner)["replay"]["sameFailure"])

    def test_malformed_base_or_limits(self):
        for obj in [None, [], "not an object", {"start": []}]:
            with self.assertRaises(ValueError):
                explore.explore(obj, "arrived", 42, 1, self.fail)
            with self.assertRaises(ValueError):
                explore.replay(obj, self.fail)
            with self.assertRaises(ValueError):
                triage.suggest(obj, "local-model")
        for low, high in [(True, .5), (-1, 0), (0, 1), (0, 0), (0, float("nan"))]:
            with self.assertRaises(ValueError):
                explore.bracket(PRESETS["detour"], "arrived", low, high, self.fail)

    def test_cli_replay_and_no_clobber(self):
        with TemporaryDirectory() as folder:
            file = Path(folder) / "result.json"
            args = ["explore", "--preset", "nominal", "--count", "1", "--output", str(file)]
            with patch("sys.argv", args), redirect_stdout(io.StringIO()):
                explore.main()
                original = file.read_bytes()
                with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                    explore.main()
                self.assertEqual(original, file.read_bytes())
            fixture = explore.explore(PRESETS["nominal"], "arrived", 42, 2,
                                      lambda c: checked(c, False))
            case = Path(folder) / "failed.json"
            case.write_text(json.dumps(fixture), encoding="utf-8")
            output = io.StringIO()
            with patch("sys.argv", ["explore", "--replay", str(case)]), redirect_stdout(output):
                explore.main()
            actual = json.loads(output.getvalue())
            self.assertEqual(actual["source"], "simulation")
            self.assertEqual(actual["config"], scenario(fixture["minimized"]))

    def test_real_planner_counterexample(self):
        runner = lambda c: run_case(c, "arrived")
        r = explore.explore(PRESETS["nominal"], "arrived", 42, 2, runner)
        self.assertEqual(len(r["samples"]), 2)
        # An improved planner may later resolve the regression.
        if r["failures"]:
            self.assertTrue(explore.replay(r, runner)["replay"]["sameFailure"])
        else:
            self.assertEqual(r["outcomes"], {"arrived": 2})


class Triage(unittest.TestCase):
    def test_passed_block_is_distinct_from_arrival(self):
        with patch("workbench.triage.HTTPConnection") as connection:
            r = run_case(PRESETS["blocked"], "blocked")
            self.assertIn("要求受阻停车", triage.diagnose(r))
            r = dict(r, expected="arrived", passed=False)
            self.assertIn("通道宽度", triage.diagnose(r))
            connection.assert_not_called()

    def test_bad_continuity_points_to_time_window(self):
        r = checked(PRESETS["nominal"])
        r.update(passed=False, frames=[{"t": 1}, {"t": 26.17}],
                 checks=[dict(passed=False, name="采样连续")])
        self.assertIn("25.17 s", triage.diagnose(r))

    @patch("workbench.triage.HTTPConnection")
    def test_model_receives_no_free_text_and_cannot_execute(self, http):
        r = checked(deepcopy(PRESETS["detour"]))
        r["name"] = "PRIVATE"
        r["events"] = [dict(kind="change", message="PRIVATE")]
        before = deepcopy(r)
        response = http.return_value.getresponse.return_value
        response.status = 200
        answer = dict(hypothesis="timing", check="sweep", probe="earlier")

        def reply():
            return json.dumps({"message": {"content": json.dumps(answer)}}).encode()

        response.read.return_value = reply()
        out = triage.suggest(r, "local-model:1")
        http.assert_called_once_with("127.0.0.1", 11434, timeout=45)
        self.assertNotIn(b"PRIVATE", http.return_value.request.call_args.kwargs["body"])
        self.assertEqual(out["candidate"]["changes"][0]["at"], 0.11)
        self.assertTrue(out["reviewRequired"])
        self.assertEqual(r, before)
        for bad in [dict(probe="unknown"), dict(probe="earlier", command="echo"),
                    dict(check=""), dict(check="bad\nfield"), dict(hypothesis="99% pass")]:
            invalid = dict(answer, **bad)
            response.read.return_value = json.dumps({"message": {"content": json.dumps(invalid)}}).encode()
            with self.assertRaises(ValueError):
                triage.suggest(r, "local-model")
        http.reset_mock()
        with self.assertRaises(ValueError):
            triage.suggest(dict(r, source="hardware"), "local-model")
        http.assert_not_called()


if __name__ == "__main__":
    unittest.main()

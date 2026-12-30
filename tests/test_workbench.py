"""Exercise public contracts on a temporary, loopback-only server."""
from http.client import HTTPConnection
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Thread
import unittest

from workbench.capture import read_trace
from workbench.core import PRESETS, VERSION, example, imported, run_case, strict_json, suite
from workbench.server import Archive, Server, report, state


class Evidence(unittest.TestCase):
    def test_end_to_end_suite(self):
        detour, closed, nominal, gap = suite()
        self.assertEqual([r["passed"] for r in (detour, closed, nominal, gap)],
                         [True, True, True, False])
        self.assertEqual(detour["metrics"]["replans"], 1)
        self.assertGreaterEqual(detour["metrics"]["minClearance"], detour["config"]["margin"])
        self.assertEqual(closed["outcome"], "blocked")
        self.assertEqual([c["name"] for c in gap["checks"] if not c["passed"]], ["采样连续"])
        self.assertEqual(gap["outcome"], "arrived")

    def test_public_report_is_current_and_contains_only_reviewed_examples(self):
        # No SQLite history or device traces should be embedded in the public report.
        file = Path(__file__).resolve().parents[1] / "examples" / "towlab.html"
        html = file.read_text(encoding="utf-8")
        data = html.split("<script>window.OFFLINE_STATE=", 1)[1].split(";</script>", 1)[0]
        snapshot = strict_json(data)
        self.assertEqual(snapshot["version"], VERSION)
        self.assertEqual(snapshot["presets"], PRESETS)
        self.assertEqual(html, report(snapshot))
        self.assertEqual(len(snapshot["runs"]), 4)
        for saved, generated in zip(snapshot["runs"], suite()):
            # Reproduce the actual inputs and outcomes without depending on
            # sub-millimetre floating point agreement across platforms.
            for field in ("source", "name", "version", "expected", "outcome", "config", "passed"):
                self.assertEqual(saved[field], generated[field])
            self.assertEqual(len(saved["frames"]), len(generated["frames"]))
            self.assertEqual(saved["checks"], generated["checks"])
            self.assertEqual(len(saved["events"]), len(generated["events"]))
            for event, expected in zip(saved["events"], generated["events"]):
                self.assertAlmostEqual(event["t"], expected["t"], places=6)
                self.assertEqual(event["message"], expected["message"])

    def test_wrong_expectation_and_replan_in_motion(self):
        run = run_case(PRESETS["blocked"], "arrived")
        self.assertFalse(run["passed"])
        d = example()
        for f in d["frames"][3:]:
            f["plan"] = 2
        self.assertFalse(imported(d)["passed"])

    def test_untrusted_summary_and_geometry(self):
        d = example()
        d.update(source="hil", passed=True, checks=[], metrics={"minClearance": 100})
        # At t=0 the obstacle overlaps the aircraft wing, well clear of the tractor.
        d["config"]["obstacles"].append(dict(x=-16, y=15, w=1, h=1))
        r = imported(d)
        self.assertFalse(r["passed"])
        self.assertLessEqual(r["metrics"]["minClearance"], 0)
        self.assertEqual(r["source"], "hil")
        d["source"] = "simulation"
        with self.assertRaises(ValueError):
            imported(d)

    def test_reject_nonfinite_or_inconsistent_samples(self):
        for text in ('{"x":1e500}', '{"x":NaN}', '{"x":0,"x":1}', '{"x":"\\ud800"}'):
            with self.subTest(text=text), self.assertRaises(ValueError):
                strict_json(text)
        for patch in [dict(t=0), dict(t=1e60), dict(yaw=None), dict(x=True), dict(plan=-1)]:
            d = example()
            d["frames"][1].update(patch)
            with self.subTest(patch=patch), self.assertRaises(ValueError):
                imported(d)
        for patch in [dict(x=2), dict(y=4), dict(yaw=30), dict(speed=4)]:
            d = example()
            d["frames"][1].update(patch)
            self.assertFalse(imported(d)["passed"])
        d = example()
        d["events"] = [dict(t=1, kind="change", message="unknown", index=1)]
        with self.assertRaises(ValueError):
            imported(d)

    def test_observer_does_not_accept_out_of_order_or_partial_stream(self):
        d = example()
        lines = [json.dumps(dict(seq=i, frame=frame)) for i, frame in enumerate(d.pop("frames"))]
        d.pop("events")
        lines.append(json.dumps(dict(seq=len(lines), outcome=d.pop("outcome"))))
        self.assertTrue(read_trace(d, lines)["passed"])
        for broken in (lines[1:], lines[:-1], [lines[0]] + lines, lines[::-1]):
            with self.assertRaises(ValueError):
                read_trace(d, broken)
        with self.assertRaises(ValueError):
            read_trace(dict(d, passed=True), lines)

    def test_isolated_export(self):
        d = example()
        d["name"] = "</script><h1>user</h1>"
        html = report(state([imported(d)]))
        self.assertNotIn(d["name"], html)
        self.assertIn("window.OFFLINE_STATE=", html)
        self.assertNotIn('src="app.js"', html)
        self.assertNotIn('href="style.css"', html)


class Service(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        temp = TemporaryDirectory()
        cls.addClassCleanup(temp.cleanup)
        cls.path = Path(temp.name) / "runs.sqlite3"
        cls.server = Server(Archive(cls.path))
        thread = Thread(target=cls.server.serve_forever, daemon=True)
        thread.start()
        cls.addClassCleanup(thread.join, 5)
        cls.addClassCleanup(cls.server.server_close)
        cls.addClassCleanup(cls.server.shutdown)

    def request(self, path, body=None, code=200, **headers):
        conn = HTTPConnection("127.0.0.1", self.server.server_port, timeout=25)
        try:
            if body is None:
                conn.request("GET", path, headers=headers)
            else:
                headers.setdefault("Content-Type", "application/json")
                conn.request("POST", path, json.dumps(body).encode(), headers)
            res = conn.getresponse()
            payload = res.read()
            self.assertEqual(res.status, code, payload[:200])
            return json.loads(payload) if res.headers.get_content_type() == "application/json" else payload
        finally:
            conn.close()

    def test_run_archive_and_download(self):
        run = self.request("/api/run", {"name": "航向", "config": PRESETS["nominal"], "expected": "arrived"})
        self.assertTrue(run["passed"])
        self.assertEqual(run["version"], VERSION)
        self.assertEqual(run, self.request(f'/api/runs/{run["id"]}.json'))
        self.assertEqual(self.request("/api/state")["runs"], Archive(self.path).recent())
        self.assertIn(run["id"].encode(), self.request("/report.html"))

    def test_import_and_reject_bad_values(self):
        record = self.request("/api/example.json")
        self.assertTrue(self.request("/api/import", record)["passed"])
        record["frames"][2]["t"] = -1
        self.request("/api/import", record, 400)
        self.request("/api/run", dict(config={"start": []}), 400)
        self.request("/api/run", dict(config=PRESETS["nominal"], expected="unsafe"), 400)
        self.request("/api/explore", dict(config=PRESETS["nominal"], expected="arrived",
                                          seed=3, count=13), 400)

    def test_reproduction(self):
        reply = self.request("/api/explore", dict(config=PRESETS["nominal"], expected="arrived",
                                                  seed=42, count=2))
        self.assertEqual(reply["trials"], 2)
        self.assertTrue(reply["runs"])
        self.assertEqual(reply["runs"][0]["exploration"]["seed"], 42)
        for run in reply["runs"]:
            self.assertEqual(run["passed"], run_case(run["config"], run["expected"])["passed"])

    def test_boundary(self):
        self.request("/api/state", code=403, Host="external.test")
        self.request("/api/run", {}, 403, Origin="https://example.org")
        self.request("/api/run", {}, 415, **{"Content-Type": "text/plain"})
        self.request("/api/run", "a" * 32768, 413)
        self.request("/api/run", code=404)
        self.request("/api/execute", {}, 404)
        self.request("/../.git/config", code=404)


class Batch(unittest.TestCase):
    def test_expected_failure_stays_visible(self):
        from workbench.regress import run
        from xml.etree import ElementTree as ET
        with TemporaryDirectory() as temp:
            folder = Path(temp) / "positive"
            self.assertTrue(run(folder))
            self.assertEqual(ET.parse(folder/"junit.xml").getroot().get("failures"), "0")
            self.assertFalse(strict_json((folder/"case-04.json").read_bytes())["passed"])
            with self.assertRaises(FileExistsError):
                run(folder)
            manifest = Path(temp) / "suite.json"
            manifest.write_text(json.dumps([dict(name="wrong", config=PRESETS["blocked"],
                                                  expected="arrived")]))
            folder = Path(temp) / "negative"
            self.assertFalse(run(folder, manifest))
            self.assertEqual(ET.parse(folder/"junit.xml").getroot().get("failures"), "1")

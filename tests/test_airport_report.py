import json
import subprocess
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

from simulation.airport.presentation.report import html, rebuild


class AirportReport(unittest.TestCase):
    def test_archived_verdict_and_camera_sync(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            case = root / "crossing"
            case.mkdir()
            (case / "airport.sdf").write_text(
                '<sdf><model name="apron"><link/></model><link name="tug"/></sdf>'
            )
            (case / "scan.json").write_text('{"stamp":1.012,"angleMin":-1,"step":1,"ranges":[2,3]}')
            (case / "camera.png").write_bytes(b"test")
            record = dict(case="crossing", passed=True,
                          frames=[dict(sensorTime=None), dict(sensorTime=1)])
            (case / "run.json").write_text(json.dumps(record))
            row = dict(case="crossing", passed=False, result="ERROR")
            (root / "summary.json").write_text(json.dumps(dict(results=[row])))
            page = rebuild(root).read_text()
            self.assertIn('"captureIndex": 1', page)
            self.assertIn('"beams": 2', page)
            self.assertIn('"passed": false', page)
            self.assertIn('"failures": ["crossing"]', page)
            self.assertEqual(json.loads((case / "run.json").read_text()), record)
            self.assertNotIn("__TELEMETRY__", page)
            subprocess.run(["node", "--check"], check=True, text=True,
                           input=page.split("<script>")[1].split("</script>")[0])

            (case / "scan.json").write_text("broken")
            page = rebuild(root).read_text()
            self.assertIn('"snapshotWarning": true', page)
            self.assertNotIn('"captureIndex":', page)

    def test_event_edges_and_missing_old_fields(self):
        script = html(Path("."), []).split("<script>")[1].split("</script>")[0]
        functions = script[script.index("const fmt="):script.index("function prepareTelemetry")]
        subprocess.run(["node"], text=True, check=True, input=functions + """
const assert=require('node:assert/strict'), labels={LOAD:'载荷'}
const f={camera:[],warnings:[],pending:[],hold:false,load:2,truth:1,v:0}
const stop={...f,hold:true,warnings:['LOAD'],trip:'LOAD',load:5,sweep:[.4]}
const events=eventsFor([f,stop,stop,f])
assert.deepEqual(events.filter(e=>e.title==='载荷锁停').map(e=>e.i),[1])
assert.equal(events.find(e=>e.title==='最小间距').i,1)
assert.equal(events.find(e=>e.title==='解除让行').i,3)
assert.equal(eventsFor([f]).some(e=>e.title==='最小间距'),false)
assert.deepEqual(eventsFor([]),[])
const clearing=eventsFor([{...stop,pending:[1,2]},{...stop,pending:[2]}])
assert.equal(clearing.find(e=>e.title==='待放行 1 人').i,1)
assert.equal(fmt(errorCm(f)),'—')
""")

    def test_protected_motion_and_sweep_evidence(self):
        from simulation.airport.application.verify import verify_telemetry

        gap = [0.8, "wings", "bus"]
        frame = dict(time=0, load=7, truth=-3, hold=True, trip=None, warnings=[],
                     v=0.2, target=0)
        run = dict(frames=[dict(frame, sweep=gap), dict(frame, time=0.2)],
                   peakKN=7, maxAngle=3, clearance=gap, passed=True)
        verify_telemetry(run)
        for change in [dict(target=1), dict(time=1), dict(load=8),
                       dict(sweep=[-1, "wings", "bus"])]:
            bad = dict(run, frames=[dict(run["frames"][0], **change), run["frames"][1]])
            with self.subTest(change=change), self.assertRaises(ValueError):
                verify_telemetry(bad)

    def test_release_requires_both_workers(self):
        from simulation.airport.application.verify import crossing_complete

        both = dict(pending=[1, 2], hold=True, v=0)
        one = dict(pending=[2], hold=True, v=0)
        clear = dict(pending=[], hold=False, v=0)
        self.assertTrue(crossing_complete([both, one, clear]))
        self.assertFalse(crossing_complete([both, clear]))
        self.assertFalse(crossing_complete([both, dict(one, hold=False), clear]))
        self.assertFalse(crossing_complete([dict(both, v=1), one, clear]))

    def test_timeout_kills_unresponsive_process(self):
        from simulation.airport.batch import run_case
        import sys

        cmd = [sys.executable, "-c",
               "import time,signal; signal.signal(signal.SIGTERM, signal.SIG_IGN); time.sleep(5)"]
        with self.assertRaises(subprocess.TimeoutExpired):
            run_case(cmd, subprocess.DEVNULL, timeout=0.2, grace=0.1)

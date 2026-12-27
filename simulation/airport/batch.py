"""One fresh Gazebo process per airport test, retaining evidence on failure."""

import argparse
import json
import os
import signal
from pathlib import Path
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
from . import assets
from .application.mission import CASES
from .application.profile import SIM, load
from .application.verify import verify
from .presentation.report import html


def summarize(root, rows):
    suite = ET.Element(
        "testsuite",
        name="airport",
        tests=str(len(rows)),
        failures=str(sum(not row["passed"] for row in rows)),
    )
    replay = []
    for row in rows:
        test = ET.SubElement(suite, "testcase", name=row["case"])
        if not row["passed"]:
            ET.SubElement(test, "failure", message=row["result"])
        file = root / row["case"] / "run.json"
        if file.exists():
            try:
                run = json.loads(file.read_text())
                run["passed"] = row["passed"]
                replay.append(run)
            except (ValueError, OSError):
                pass  # Preserve failure evidence even if the subprocess was interrupted.
    ET.ElementTree(suite).write(root / "junit.xml", encoding="utf-8")
    (root / "summary.json").write_text(
        json.dumps(
            dict(
                companion=assets.LOCK["revision"],
                revision=os.getenv("SOURCE_REVISION"),
                results=rows,
            ),
            indent=2,
        )
    )
    (root / "index.html").write_text(html(root, replay))


def run_case(cmd, log):
    # Terminate controller_server too if its parent stops making progress.
    with subprocess.Popen(
        cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True
    ) as proc:
        try:
            status = proc.wait(timeout=540)
            if status:
                raise subprocess.CalledProcessError(status, cmd)
        finally:
            try:
                os.killpg(proc.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("cases", nargs="*", help=", ".join(CASES))
    parser.add_argument("--profile", type=Path, default=SIM)
    args = parser.parse_args()
    load(args.profile, "sim")
    cases = args.cases or list(CASES)
    if not set(cases) <= CASES.keys() or len(set(cases)) != len(cases):
        parser.error("Expected distinct cases from " + ", ".join(CASES))
    data = assets.prepare()
    Path("results").mkdir(exist_ok=True)
    root = Path(tempfile.mkdtemp(prefix="airport.", dir="results")).resolve()
    root.chmod(0o755)
    print(root, flush=True)
    rows = []
    for case in cases:
        row = {"case": case, "passed": False, "result": "ERROR"}
        with (root / (case + ".log")).open("w") as log:
            try:
                run_case(
                    [
                        sys.executable,
                        "-m",
                        "simulation.airport.application.mission",
                        case,
                        root,
                        data,
                        args.profile.resolve(),
                    ],
                    log,
                )
                subprocess.run(
                    ["gz", "sdf", "-k", root / case / "airport.sdf"],
                    stdout=log,
                    stderr=subprocess.STDOUT,
                    timeout=30,
                    check=True,
                )
                row = json.loads((root / case / "run.json").read_text())
                verify(root / case, row)
                del row["frames"], row["objects"]
            except (subprocess.SubprocessError, ValueError, OSError) as err:
                row = {"case": case, "passed": False, "result": "ERROR"}
                print(err, file=log)
        print(case, row["result"], row["passed"], flush=True)
        rows.append(row)
    summarize(root, rows)
    return 0 if all(r["passed"] for r in rows) else 1


if __name__ == "__main__":
    sys.exit(main())

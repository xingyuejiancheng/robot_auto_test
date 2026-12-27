"""One fresh Gazebo process per airport test, retaining evidence on failure."""

import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
from . import assets
from .mission import CASES
from .plan import PARTS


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
    template = (assets.HERE / "report.html").read_text()
    (root / "index.html").write_text(
        template.replace(
            "__DATA__",
            json.dumps({"runs": replay, "parts": PARTS}).replace("</", "<\\/"),
        )
    )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("cases", nargs="*", help=", ".join(CASES))
    args = parser.parse_args()
    cases = args.cases or list(CASES)
    if not set(cases) <= CASES.keys() or len(set(cases)) != len(cases):
        parser.error("Expected distinct cases from " + ", ".join(CASES))
    data = assets.prepare()
    Path("results").mkdir(exist_ok=True)
    root = Path(tempfile.mkdtemp(prefix="airport.", dir="results")).resolve()
    root.chmod(0o755)
    print(root, flush=True)
    subprocess.run(
        [
            "g++",
            "-std=c++17",
            "-O2",
            "-shared",
            "-fPIC",
            assets.HERE / "tracker.cpp",
            "-o",
            root / "tracker.so",
        ],
        check=True,
    )
    rows = []
    for case in cases:
        row = {"case": case, "passed": False, "result": "ERROR"}
        with (root / (case + ".log")).open("w") as log:
            try:
                subprocess.run(
                    [
                        sys.executable,
                        "-m",
                        "simulation.airport.mission",
                        case,
                        root,
                        data,
                    ],
                    stdout=log,
                    stderr=subprocess.STDOUT,
                    timeout=300,
                    check=True,
                )
                subprocess.run(
                    ["gz", "sdf", "-k", root / case / "airport.sdf"],
                    stdout=log,
                    stderr=subprocess.STDOUT,
                    timeout=30,
                    check=True,
                )
                row = json.loads((root / case / "run.json").read_text())
                del row["frames"], row["objects"]
            except (subprocess.SubprocessError, ValueError, OSError) as err:
                print(err, file=log)
        print(case, row["result"], row["passed"], flush=True)
        rows.append(row)
    summarize(root, rows)
    return 0 if all(r["passed"] for r in rows) else 1


if __name__ == "__main__":
    sys.exit(main())

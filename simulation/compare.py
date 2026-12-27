"""Generate comparison rows from verified motion reports, including failures."""
import csv
import json
from pathlib import Path
import subprocess
import sys
from check_exit import check_exit


def read_result(directory):
    target = json.loads((directory / "target.json").read_text())
    mission = json.loads((directory / "mission.json").read_text())
    row = {"profile": directory.name.split(".")[0], "scenario": mission["id"],
           "run": directory.name, "status": "INCOMPLETE", "plugin": target["expectedPlugin"]}
    row["shutdown"] = "unverified"
    reports = list(directory.glob("*/nav2-0.json"))
    if len(reports) != 1:
        return row
    session = json.loads(reports[0].read_text())
    row["status"] = session["status"]
    if session["passed"]:
        check = subprocess.run(["node", "verify-report.mjs", str(reports[0].parent),
                                "external", str(directory / "mission.json"), str(directory / "target.json")],
                               stdout=subprocess.DEVNULL)
        log = (directory / "gazebo.log").read_text()
        shutdown = directory / "shutdown.log"
        try:
            check_exit(log)
            if shutdown.exists() and not any(s in shutdown.read_text() for s in ("Traceback", "Lifecycle shutdown failed")):
                row["shutdown"] = "SIGINT fallback" if shutdown.stat().st_size else "clean"
        except ValueError:
            pass
        if check.returncode:
            row["status"] = "INVALID"
        elif row["shutdown"] == "unverified":
            row["status"] = "CLEANUP_ERROR"
        elif "Goal succeeded" not in log or "Created controller : FollowPath of type " + row["plugin"] not in log:
            row["status"] = "INCOMPLETE"
        else:
            response = session["response"]
            for key in ["positionErrorM", "yawErrorRad", "simSec", "durationSec", "pathLengthM", "odomSamples"]:
                row[key] = round(response[key], 5)
            for key in ["worldErrorM", "worldYawErrorRad"]:
                if key in response:
                    row[key] = round(response[key], 5)
    return row


if __name__ == "__main__":
    if len(sys.argv) < 2:
        sys.exit("Usage: python3 simulation/compare.py results/stock.RUN results/bicycle.RUN")
    rows = [read_result(Path(arg)) for arg in sys.argv[1:]]
    writer = csv.DictWriter(sys.stdout, fieldnames=list(dict.fromkeys(k for r in rows for k in r)))
    writer.writeheader()
    writer.writerows(rows)
    sys.exit(int(any(row["status"] != "PASS" for row in rows)))

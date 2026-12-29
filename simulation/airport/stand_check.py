"""Run requests through the public launcher, one Gazebo process per trial."""

import argparse
import json
import subprocess
from dataclasses import asdict
from math import radians
from pathlib import Path

from .algorithms.planning import apron
from .algorithms.routing import Stand
from .application.stand_verify import verify

DEFAULT_TARGET = "--target -95 -35 45"
CASES = {
    "detour": ("COMPLETE", DEFAULT_TARGET + " --crossing --closure -58 10 3 3"),
    "mirror": ("COMPLETE", "--gap 4 --target -78 20 -30"),
    "blocked": ("BLOCKED", DEFAULT_TARGET + " --closure -95 -35 10 8"),
    "camera": ("SENSOR", DEFAULT_TARGET + " --fault blind"),
    "position": ("RTK", DEFAULT_TARGET + " --fault rtk"),
    "no_tag": ("VISION", DEFAULT_TARGET + " --fault marker"),
    "north90": ("COMPLETE", "--target 80 100 90"),
    "a12": (
        "COMPLETE",
        "--target 160 32 0"
        + "".join(f" --obstacle {x} {y} {l} {w}" for _, x, y, l, w in apron("A12")),
    ),
}


def requested_goal(options):
    words = options.split()
    i = words.index("--target") + 1
    x, y, yaw = map(float, words[i : i + 3])
    return Stand(x, y, radians(yaw))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("cases", nargs="*")
    args = parser.parse_args()
    if set(args.cases) - CASES.keys():
        parser.error("Valid cases are " + ", ".join(CASES))
    args.out.mkdir(parents=True, exist_ok=True)
    results = {}
    for case in args.cases or CASES:
        expected, options = CASES[case]
        goal = requested_goal(options)
        out = args.out / case
        out.mkdir()
        command = [
            "bash",
            "simulation/run.sh",
            "airport",
            "stand",
            *options.split(),
            "--out",
            str(out),
        ]
        print(case, *command, flush=True)
        with (out / "server.log").open("w") as log:
            status = subprocess.run(
                command, check=False, stdout=log, stderr=subprocess.STDOUT, timeout=900
            )
        result = {"code": status.returncode, "expected": expected, "command": command}
        try:
            run = json.loads((out / "run.json").read_text())
            request = json.loads((out / "request.json").read_text())
            result["observed"] = run["result"]
            result["metrics"] = verify(run, goal)
            result["passed"] = (
                run["result"] == expected
                and request["goal"] == asdict(goal)
                and all(
                    request[k] == run[k]
                    for k in ("obstacles", "closure", "crossing", "fault")
                )
                and status.returncode == int(expected != "COMPLETE")
                and result["metrics"] == json.loads((out / "metrics.json").read_text())
            )
        except (ValueError, KeyError, OSError) as exc:
            result.update(passed=False, error=str(exc))
        print(result, flush=True)
        results[case] = result
        (args.out / "summary.json").write_text(json.dumps(results, indent=2))
    return int(not all(r["passed"] for r in results.values()))


if __name__ == "__main__":
    raise SystemExit(main())

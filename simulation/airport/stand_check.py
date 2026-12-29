"""Run requests through the public launcher, one Gazebo process per trial."""

import argparse
import json
import subprocess
from pathlib import Path

from .algorithms.routing import Stand
from .application.stand_verify import verify

CASES = {
    "detour": ("COMPLETE", "--target -95 -35 45 --crossing --closure -58 10 3 3"),
    "mirror": ("COMPLETE", "--gap 4 --target -78 20 -30"),
    "blocked": ("BLOCKED", "--closure -95 -35 10 8"),
    "camera": ("SENSOR", "--fault blind"),
    "position": ("RTK", "--fault rtk"),
    "no_tag": ("VISION", "--fault marker"),
}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("cases", nargs="*")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    results = {}
    for case in args.cases or CASES:
        expected, options = CASES[case]
        out = args.out / case
        out.mkdir()
        command = ["bash", "simulation/run.sh", "airport", "stand", *options.split(), "--out", str(out)]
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
            result["metrics"] = verify(run, Stand(**request["goal"]))
            result["passed"] = (
                run["result"] == expected
                and status.returncode == int(expected != "COMPLETE")
                and (out / "metrics.json").exists()
            )
        except (ValueError, KeyError, OSError) as exc:
            result.update(passed=False, error=str(exc))
        print(result, flush=True)
        results[case] = result
        (args.out / "summary.json").write_text(json.dumps(results, indent=2))
    return int(not all(r["passed"] for r in results.values()))


if __name__ == "__main__":
    raise SystemExit(main())

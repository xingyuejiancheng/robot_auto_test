"""Create a self-contained overview from recorded physics frames, never a new trial."""

import argparse
import base64
import gzip
import json
from pathlib import Path

from ..algorithms.routing import Stand
from ..application.stand_verify import verify
from ..stand_check import CASES, requested_goal


def read_run(folder):
    raw = folder / "run.json"
    if raw.exists():
        return json.loads(raw.read_text())
    return json.loads(gzip.decompress((folder / "run.json.gz").read_bytes()))


def playback(folder, expected=None):
    run = read_run(folder)
    request = json.loads((folder / "request.json").read_text())
    goal = Stand(**request["goal"])
    if expected and (
        goal != requested_goal(expected[1]) or run["result"] != expected[0]
    ):
        raise ValueError(f"Unexpected request or outcome in {folder}")
    if any(run[k] != request[k] for k in ("obstacles", "closure", "crossing", "fault")):
        raise ValueError(f"Scene does not match request in {folder}")
    metrics = verify(run, goal)
    frames = [
        {
            key: f.get(key)
            for key in (
                "t",
                "phase",
                "state",
                "angle",
                "load",
                "height",
                "speed",
                "slides",
                "wall",
                "person",
                "hold",
                "replan",
                "gap",
                "contact",
                "trip",
                "command",
            )
        }
        for f in run["frames"]
    ]
    plans = [
        {"t": p["t"], "path": [p["start"][:2]] + [s[2][:2] for s in p["steps"] or []]}
        for p in run["plans"]
    ]
    pictures = {}
    for name in ("approach", "aligned", "worker"):
        file = folder / (name + ".png")
        if file.exists() and (name != "worker" or run["crossing"]):
            data = base64.b64encode(file.read_bytes()).decode("ascii")
            pictures[name] = "data:image/png;base64," + data
    worker = (
        json.loads((folder / "worker.json").read_text())
        if "worker" in pictures
        else None
    )
    return {
        "result": run["result"],
        "metrics": metrics,
        "goal": run["goal"],
        "frames": frames,
        "plans": plans,
        "objects": run["obstacles"],
        "barrier": run["closure"],
        "pictures": pictures,
        "box": worker["hit"]["box"] if worker else None,
        "stamp": worker["t"] if worker else None,
    }


def report(folder, output):
    if (folder / "summary.json").exists():
        summary = json.loads((folder / "summary.json").read_text())
        data = {
            name: playback(folder / name, options)
            for name, options in CASES.items()
            if name in summary
        }
        if (
            set(summary) != set(data)
            or not data
            or not all(row["passed"] for row in summary.values())
        ):
            raise ValueError("Expected a validated stand suite")
    else:
        data = {"single": playback(folder)}
    template = Path(__file__).with_name("stand.html").read_text()
    payload = json.dumps(data, allow_nan=False, separators=(",", ":")).replace(
        "<", "\\u003c"
    )
    output.write_text(template.replace("__DATA__", payload))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("folder", type=Path, help="One mission or a stand_check suite")
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    report(args.folder, args.output)

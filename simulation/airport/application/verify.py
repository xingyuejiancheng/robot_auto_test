"""Reconcile archived NMEA observations, commands and handling with each trial."""

import json
import math
from pathlib import Path
import sys

from ..algorithms.rtk import Receiver, Survey
from ..algorithms.vehicle import LIFT


def require(valid, message):
    if not valid:
        raise ValueError(message)


def verify(folder, run):
    frames = run["frames"]
    if run["result"] == "BLOCKED":
        require(
            not frames and not (folder / "nav2.log").exists(), "blocked mission started"
        )
        return
    require(frames and run["commands"] > 0, "missing navigation data")
    with (folder / "rtk.jsonl").open() as stream:
        observations = iter(stream)
        profile = folder / "profile.json"
        rx = (
            Receiver(Survey(**json.loads(profile.read_text())["survey"]))
            if profile.exists()
            else Receiver()
        )
        reason = None
        for frame in frames:
            if not reason:
                for delay in (0.1, 0):
                    msg = json.loads(next(observations, "null"))
                    require(
                        msg is not None
                        and abs(msg["stamp"] - (0.5 + frame["time"] - delay)) < 1e-6,
                        "RTK sample time",
                    )
                    try:
                        pose = rx.fix(**msg)
                    except ValueError as exc:
                        reason = str(exc)
                        break
            if reason:
                require(
                    frame["fix"] is None
                    and frame["rtkReason"] == reason
                    and frame["trip"] == "RTK"
                    and frame["command"] == 0,
                    "motion after RTK fault",
                )
            else:
                require(frame["fix"] == list(pose), "position disagrees with NMEA")
        require(next(observations, None) is None, "unconsumed observations")
    require(
        (reason == "NOT_FIXED") if run["case"] == "rtk_loss" else reason is None,
        "unexpected RTK status",
    )
    capture = json.loads((folder / "capture.json").read_text())[-1]
    require(
        capture["phase"] == "LOCKED" and abs(capture["wheels"] - LIFT) < 0.003,
        "nose gear not lifted",
    )
    released = (folder / "release.json").exists()
    require(released == (run["result"] == "ARRIVED"), "inconsistent release")
    if released:
        end = json.loads((folder / "release.json").read_text())[-1]
        require(
            end["phase"] == "WITHDRAW"
            and abs(end["wheels"]) < 0.003
            and frames[-1]["v"] < 0.01,
            "unsafe release",
        )
    if run["case"] == "crossing":
        require(
            any(len(f["pending"]) >= 2 and f["v"] < 0.01 for f in frames),
            "no stationary dual hold",
        )
        # The first person clearing must leave the second person's brake active.
        dual = next(i for i, f in enumerate(frames) if len(f["pending"]) >= 2)
        tail = frames[dual:]
        first = next((i for i, f in enumerate(tail) if len(f["pending"]) < 2), None)
        require(
            first is not None
            and len(tail[first]["pending"]) == 1
            and tail[first]["hold"],
            "premature departure",
        )
        require(not frames[-1]["pending"], "uncleared crossing")


if __name__ == "__main__":
    root = Path(sys.argv[1])
    summary = json.loads((root / "summary.json").read_text())
    require(summary["results"], "empty suite")
    for row in summary["results"]:
        directory = root / row["case"]
        data = json.loads((directory / "run.json").read_text())
        require(
            row["passed"] and data["passed"] and row["result"] == data["result"],
            "failed trial",
        )
        verify(directory, data)
        print(row["case"], "OK")

"""Reconcile archived NMEA observations, commands and handling with each trial."""

import json
import math
from pathlib import Path
import sys

from ..algorithms.rtk import Receiver
from ..algorithms.vehicle import LIFT


def require(valid, message):
    if not valid:
        raise ValueError(message)


def verify_telemetry(run):
    frames = run["frames"]
    reverse = run.get("pushback", False)
    for i, f in enumerate(frames):
        require(f["time"] == round(i * 0.2, 2), "control sample time")
        require(math.isfinite(f["v"]) and (reverse or f["v"] >= 0), "invalid speed")
    require(max(f["load"] for f in frames) == run["peakKN"], "load peak mismatch")
    require(max(abs(f["truth"]) for f in frames) == run["maxAngle"], "angle peak mismatch")
    if not any("target" in f or "sweep" in f for f in frames):
        return  # Archived reports predate per-interval protection records.
    gaps = []
    for i, f in enumerate(frames):
        target = f.get("target")
        require(target is not None and 0 <= target * (f["direction"] if reverse else 1) <= 2.2, "invalid protected speed")
        if f["hold"] or f["trip"]:
            require(target == 0, "motion target during hold or trip")
        if f["warnings"]:
            require(abs(target) <= 1.45, "warning speed limit")
        advanced = i < len(frames) - 1 or "endPose" in run
        require(("sweep" in f) == advanced, "missing or unexpected sweep")
        if advanced:
            gap = f["sweep"]
            require(len(gap) == 3 and math.isfinite(gap[0]), "invalid sweep")
            gaps.append(gap)
    require(min(gaps, default=None) == run["clearance"], "clearance mismatch")
    if run["passed"]:
        require(gaps and min(gaps)[0] > 0, "unsafe clearance")


def verify_pushback(run):
    """Recompute direction, interlocks and endpoint errors from recorded poses."""
    from ..algorithms.pushback import mission_route, AUTO_CASE

    frames = run["frames"]
    legs, goal = mission_route(run["case"])
    segment = 0
    locked = None
    for i, f in enumerate(frames):
        if f["leg"] != segment:
            require(f["leg"] == segment+1 and i >= 4, "skipped gear")
            require(all(abs(g["v"]) < .01 and abs(g["encoder"]) < .01
                        and g["target"] == 0 and not g["hold"] and not g["trip"]
                        and g["remaining"] == 0 for g in frames[i-4:i]),
                    "gear change before standstill")
            segment += 1
        require(segment < len(legs) and f["direction"] == legs[segment][0],
                "incorrect direction")
        require(0 <= f["command"]*f["direction"] <= 1.6, "invalid command")
        require(abs(f["target"]) <= abs(f["command"]), "unexpected acceleration")
        if i:
            x, y, t = frames[i-1]["pose"][:3]
            longitudinal = ((f["pose"][0]-x)*math.cos(t) +
                            (f["pose"][1]-y)*math.sin(t))/.2
            require(abs(longitudinal-f["v"]) < .001, "signed speed disagrees with pose")
        locked = locked or f["trip"]
        require(f["trip"] == locked, "trip latch cleared")
    if not run["passed"]:
        return
    require(any(f["v"] < -.1 for f in frames), "no reverse travel")
    require(abs(frames[-1]["v"]) < .01 and abs(frames[-1]["encoder"]) < .01,
            "vehicle not stopped")
    if run["case"] == "p08":
        require(locked == run["result"] == "FOLD" and
                any("ANGLE" in f["warnings"] and not f["trip"] for f in frames),
                "missing predictive fold stop")
        return
    require(not locked and run["result"] == "ARRIVED" and segment == len(legs)-1,
            "incomplete pushback")
    end = frames[-1]["pose"]
    if run["case"] == AUTO_CASE:
        from ..algorithms.routing import Stand
        require(Stand(*goal[:3]).matches(end), "automatic route pose mismatch")
    require(math.dist(end[:2], goal[:2]) < .4 and math.dist(end[6:8], goal[6:8]) < .4
            and abs(math.degrees(end[8]-goal[8])) < 1.5, "pushback endpoint mismatch")
    if run["case"] == "p07":
        require(any(f["pending"] and f["hold"] and abs(f["v"]) < .01 for f in frames)
                and not frames[-1]["hold"], "missing stop for pedestrian")
        first = next(i for i,f in enumerate(frames) if f["hold"])
        last = max(i for i,f in enumerate(frames) if f["hold"])
        require(all(f["hold"] for f in frames[first:last+1]), "interrupted pedestrian hold")
        require(frames[last]["people"][0][1] > 20, "released before wing clearance")


def verify(folder, run):
    frames = run["frames"]
    if run["result"] == "BLOCKED":
        require(
            not frames and not (folder / "nav2.log").exists(), "blocked mission started"
        )
        return
    require(frames and run["commands"] > 0, "missing navigation data")
    verify_telemetry(run)
    if run.get("pushback"):
        verify_pushback(run)
    with (folder / "rtk.jsonl").open() as stream:
        observations = iter(stream)
        rx = Receiver()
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
            and abs(frames[-1]["v"]) < 0.01,
            "unsafe release",
        )
    if run["case"] == "crossing":
        require(crossing_complete(frames), "missing dual hold or premature departure")


def crossing_complete(frames):
    """Both workers must be held at rest before clearing one at a time."""
    dual = next((i for i, f in enumerate(frames)
                 if len(f["pending"]) >= 2 and f["hold"] and f["v"] < 0.01), None)
    if dual is None:
        return False
    first = next((f for f in frames[dual:] if len(f["pending"]) < 2), None)
    return (first is not None and len(first["pending"]) == 1
            and all(f["hold"] == bool(f["pending"]) for f in frames)
            and not frames[-1]["pending"])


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

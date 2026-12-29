"""Re-evaluate saved Gazebo poses against the *request*, never the final waypoint."""

from dataclasses import asdict
from itertools import groupby, pairwise
from math import degrees, dist

from ..algorithms.planning import sweep
from ..algorithms.routing import wrap
from .verify import require


def path_gap(plan, obstacles):
    states = [plan["start"]] + [step[2] for step in plan["steps"] or []]
    return min((sweep(a, b, obstacles)[0] for a, b in pairwise(states)), default=None)


def verify(run, goal):
    require(run["goal"] == asdict(goal), "unexpected stand pose")
    frames, plans = run["frames"], run["plans"]
    require(frames and frames[-1]["stopped"], "not stopped")
    require(
        all(p["goal"] == asdict(goal) for p in plans), "goal changed during planning"
    )
    trip = None
    for i, frame in enumerate(frames):
        require(abs(frame["t"] - (0.5 + i * 0.2)) < 0.0001, "time discontinuity")
        if i:
            prev = frames[i - 1]["state"]
            for j in (0, 6):
                require(
                    dist(prev[j : j + 2], frame["state"][j : j + 2]) < 0.45, "pose jump"
                )
        trip = trip or frame["trip"]
        require(trip == frame["trip"], "trip cleared")
        if trip or frame.get("hold") or frame.get("replan"):
            require(frame["command"] == 0.0, "command while stopped")
    if run["result"] != "COMPLETE":
        require(trip and run["result"] == trip, "missing failure trip")
        return {"stop": trip, "stopped": True}
    require(not trip and not run["fault"], "fault during service")
    require(
        all(abs(f["angle"]) < 32 and 0 <= f["load"] < 72 for f in frames),
        "physical trip threshold exceeded",
    )
    groups = {key: list(g) for key, g in groupby(frames, key=lambda f: f["phase"])}
    require(
        list(groups)
        == ["APPROACH", "CLAMP", "LIFT", "PUSH", "LOWER", "OPEN", "RETREAT"]
        and sum(map(len, groups.values())) == len(frames),
        "phase order",
    )
    for group in groups.values():
        require(all(f["stopped"] for f in group[-3:]), "unsettled transition")
    require(
        all(f["tag"] and abs(f["tag"]["gap"]) < 0.003 for f in groups["APPROACH"][-3:]),
        "unverified visual approach",
    )
    push = groups["PUSH"]
    require(plans and all(p["steps"] for p in plans), "empty plan")
    for plan in plans:
        require(goal.matches(plan["steps"][-1][2]), "planned endpoint mismatch")
    for f in push:
        require(
            0.155 < f["height"] < 0.20
            and min(f["slides"][:2]) > 0.54
            and all(
                any(p.startswith("pad") for p in c) and "ground_c" not in c
                for c in f["contact"].values()
            ),
            "wheel support lost",
        )
        require(
            abs(f["cameraTime"] - f["t"] + 0.1) < 0.015
            and abs(f["forceTime"] - f["t"]) < 0.03,
            "stale observation",
        )
    rear = push[-1]["state"]
    require(goal.matches(rear), "measured stand pose missed")
    leave = groups["RETREAT"]
    require(goal.matches(leave[0]["state"]), "release moved aircraft")
    for f in leave:
        require(
            max(f["slides"]) < 0.005
            and all(c == ["ground_c"] for c in f["contact"].values()),
            "release interlock",
        )
        require(dist(leave[0]["state"][6:8], f["state"][6:8]) < 0.05, "aircraft drift")
    separation = dist(leave[-1]["state"][3:5], leave[-1]["state"][6:8])
    require(separation > 7.7, "incomplete retreat")
    metrics = {
        "seconds": frames[-1]["t"],
        "rearError": dist(rear[:2], (goal.x, goal.y)),
        "headingErrorDeg": abs(degrees(wrap(rear[8] - goal.yaw))),
        "minLift": min(f["height"] for f in push),
        "departure": separation,
        "maxLoadKN": max(f["load"] for f in frames),
        "maxAngleDeg": max(abs(f["angle"]) for f in frames),
    }
    if run["crossing"]:
        hits = [f for f in push if any(h["score"] > 0 for h in f["vision"]["hits"])]
        held = [f for f in push if f["stopped"] and f["vision"]["pending"]]
        require(len(hits) >= 3 and held, "missing positive RGB observations or stop")
        require(
            any(
                f["t"] > held[-1]["t"]
                and abs(f["speed"]) > 0.2
                and f["plan"] == held[-1]["plan"]
                for f in push
            ),
            "no same-route resume",
        )
        metrics.update(workerFrames=len(hits), stoppedFrames=len(held))
    if run["closure"]:
        barrier = run["closure"]
        require(len(plans) == 2, "no replacement path")
        restart = next((f for f in push if f["t"] == plans[1]["t"]), None)
        require(
            restart
            and restart["stopped"]
            and tuple(plans[1]["start"][:3]) == tuple(restart["estimate"])
            and barrier not in plans[0]["objects"]
            and barrier in plans[1]["objects"],
            "replacement path was not planned from the stopped fix with the closure",
        )
        old, new = [path_gap(p, [barrier]) for p in plans]
        require(old <= 0 and new >= 1.5, "invalid detour")
        require(
            all(
                f["wall"] and dist(f["wall"], (*barrier[1:3], 0.0)) < 0.01
                for f in frames
                if f["t"] >= plans[1]["t"]
            ),
            "closure did not persist",
        )
        metrics.update(oldGap=old, newGap=new)
    metrics["actualGap"] = min(f["gap"][0] for f in frames if "gap" in f)
    require(metrics["actualGap"] > 0, "non-positive swept clearance")
    return metrics

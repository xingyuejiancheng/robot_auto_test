"""Distance-stepped ideal actuator simulation. No ROS or vehicle interfaces."""
import argparse
import json
from dataclasses import asdict
from math import degrees, isfinite
from pathlib import Path
from ..algorithms.planning import apron, move, sweep, clearance
from ..algorithms.routing import Stand, search
from ..algorithms.rtk import train_state
from ..algorithms.pushback import brake_risk
from ..algorithms.safety import Guard
from ..algorithms.tracking import Crossing, Track
from ..algorithms.vehicle import OFFSET


def simulate(start, target, obstacles=(), events=()):
    goal = Stand(*target)
    state = train_state(start, 0, OFFSET)
    if not all(map(isfinite, state)):
        raise ValueError("Invalid start")
    objects = list(obstacles)
    changes = {}
    for event in events:
        changes.setdefault(event["step"], []).append(event)
    guard = Guard()
    crossing = Crossing()
    plans, trace = [], []
    speed = 0.
    step = 0
    hold = False
    path = None
    index = 0

    def finish(result):
        return dict(result=result, goal=asdict(goal), reference="tug rear axle",
                    plans=plans, trace=trace, final=state, speed=0., trip=guard.trip)

    while True:
        changed = False
        for event in changes.pop(step, []):
            if "tracks" in event:
                # Surveyed +X approach only. A missing track cannot release a stop.
                crossing.update([Track(*t) for t in event["tracks"]], state[0], goal.y)
            if "person" in event:
                hold = event["person"]
            if "add" in event:
                objects.append(event["add"])
                changed = True
        if any(len(o) != 5 or not all(map(isfinite, o[1:])) or min(o[3:]) <= 0
               for o in objects):
            raise ValueError("Invalid obstacle")
        guard.update(degrees(state[2]-state[8]), 0.)
        if guard.trip or clearance(state, objects)[0] < .5:
            return finish(guard.trip or "CLEARANCE")
        if changed:
            speed = 0.
            trace.append([step, "ROAD_UPDATE", state, speed])
            path = None
        if hold or crossing.hold:
            speed = 0.
            trace.append([step, "PEDESTRIAN" if crossing.hold else "HOLD", state, speed])
            if not changes:
                return finish("HOLD")
            step += 1
            continue
        if path is None:
            path = search(state, goal, objects)
            plans.append(dict(step=step, goal=asdict(goal), objects=list(objects),
                              distances=[p[0] for p in path or []], states=[state]+[p[2] for p in path or []]))
            index = 0
            if path is None:
                return finish("BLOCKED")
        if index == len(path):
            return finish("ARRIVED" if goal.matches(state) else "MISSED")
        ds, delta, _ = path[index]
        direction = 1 if ds > 0 else -1
        if index and path[index-1][0]*ds < 0:
            speed = 0.
            trace.append([step, "SHIFT", state, speed])
        remaining = 0.
        for length, _, _ in path[index:]:
            if length*direction < 0:
                break
            remaining += abs(length)
        risk = brake_risk(state, direction, speed, delta, objects, 32)
        if risk:
            guard.trip = risk
            return finish(risk)
        if direction > 0:
            speed = guard.limit(2., delta, abs(speed), state, objects, state[0]+remaining, hold)
        else:
            speed = -min(1. if guard.warnings else 1.45, remaining)
        nxt = move(state, ds, delta)
        gap = sweep(state, nxt, objects)[0]
        if speed == 0 or gap < .5:
            return finish(guard.trip or "BLOCKED")
        state = nxt
        trace.append([step, "MOVE", state, speed, gap])
        step += 1
        index += 1


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("request", type=Path, help="JSON scenario map")
    parser.add_argument("--out", type=Path, default=Path("results/routes"))
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    failed = False
    for name, request in json.loads(args.request.read_text()).items():
        if not name.isidentifier():
            parser.error("Invalid case name")
        expected = request.pop("expected", "ARRIVED")
        if "apron" in request:
            request["obstacles"] = apron(request.pop("apron"))
        result = simulate(**request)
        (args.out / (name+".json")).write_text(json.dumps(result, allow_nan=False))
        print(name, result["result"], len(result["plans"]), result["final"][:3])
        failed |= result["result"] != expected
    return int(failed)


if __name__ == "__main__":
    raise SystemExit(main())

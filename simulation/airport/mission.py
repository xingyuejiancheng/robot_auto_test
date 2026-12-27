"""Closed-loop towing trial. Run from the repository root as a module."""

from pathlib import Path
from math import degrees, hypot, isfinite, sqrt
import ctypes as ct
import sys
import json
from .world import world, BAR, OFFSET, STEP
from .plan import GOAL, STANDS, apron, move, path_at, plan, sweep
from .safety import Crossing, Guard, scan, detect

CASES = {
    "arrival": ("A12", "ARRIVED"),
    "crossing": ("B07", "ARRIVED"),
    "closed": ("A12", "BLOCKED"),
    "load": ("A12", "LOAD"),
    "angle": ("B07", "ANGLE"),
    "blind": ("A12", "SENSOR"),
}


def tracker(lib):
    solve = ct.CDLL(str(lib.resolve())).steering
    number = ct.c_double
    solve.argtypes = [ct.POINTER(number), ct.POINTER(number), ct.c_int, number, number]
    solve.restype = number

    def steer(state, goal, route, speed, last):
        points = [
            path_at(min(GOAL, state[0] + 0.5 * i), goal, route) for i in range(15)
        ]
        angle = solve(
            (number * 3)(*state[:3]),
            (number * 45)(*(v for pt in points for v in pt)),
            len(points),
            speed,
            last,
        )
        if not isfinite(angle):
            raise RuntimeError("invalid steering")
        return angle

    return steer


def run(case, root, data):
    import os, uuid

    os.environ["GZ_PARTITION"] = "airport_" + uuid.uuid4().hex
    from .physics import Rig

    sys.path.insert(0, str(data.resolve()))
    from tug_perception.scene import LidarScene, Scene
    from tug_perception.estimator import estimate

    stand, expected = CASES[case]
    goal = STANDS[stand]
    objects = apron(stand, case == "closed")
    route, rejected = plan(stand, objects)
    out = root / case
    out.mkdir(parents=True, exist_ok=True)
    person = (116.0, goal - 24.0)
    file = world(data, out, objects, person)
    frames = []
    report = dict(
        case=case,
        stand=stand,
        goal=[GOAL, goal],
        objects=objects,
        route=route,
        rejected=rejected,
        expected=expected,
        frames=frames,
    )
    if not route:
        return dict(report, result="BLOCKED", passed=expected == "BLOCKED")
    rig = Rig(file, person)
    steer = tracker(root / "tracker.so")
    lidar = LidarScene(seed=247)
    guard = Guard(
        angles=(5, 10) if case == "angle" else (15, 32),
        loads=(8, 20) if case == "load" else (36, 72),
    )
    report["limits"] = guard.limits
    crossing = Crossing()
    worst = (1e6, "", "")
    last = 0.0
    stopped = False
    actual_speed = 0.0
    errors = []
    status = "TIMEOUT"
    for k in range(800):
        state = rig.state
        person = rig.observed_person
        x, y, t, hx, hy, b, nx, ny, a = state
        # Generate first returns in the rear-facing tug frame. Transform the
        # estimated wheel normal into aircraft coordinates, never fit the joint.
        if k % 2 == 0:
            bearing = degrees(b - t)
            sample = Scene("tow", hypot(nx - hx, ny - hy), bearing, bearing)
            points = [] if case == "blind" and k >= 40 else lidar.scan(sample)
            fit = estimate(points)
            angle = None if fit.angle is None else fit.angle + degrees(t - a)
        if angle is not None:
            errors.append(abs(angle + degrees(rig.joint)))
        load = rig.peak / 1000
        guard.update(angle, load, abs(rig.tick * STEP - rig.stamp) > 0.12)
        candidates = detect(scan(state, objects, person), objects)
        hold = crossing.update(candidates, x, goal)
        if hold and max(rig.speed, actual_speed) < 0.01:
            stopped = True
        delta = steer(state, goal, route, rig.speed, last) if not guard.trip else last
        last = delta
        # Project a braking corridor along the current curvature.
        predicted = state
        for _ in range(6):
            next_state = move(
                predicted, (rig.speed**2 / 1.6 + rig.speed * 0.4 + 0.3) / 6, delta
            )
            if sweep(predicted, next_state, objects)[0] < 0.5:
                guard.trip = guard.trip or "CLEARANCE"
            predicted = next_state
        remaining = GOAL - x
        target = min(
            1.45 if guard.warnings else 2.2,
            max(0, sqrt(max(0, 1.1 * (remaining - 0.04) + 0.11**2)) - 0.11),
            max(0, 1.1 * remaining),
        )
        if guard.trip or hold:
            target = 0.0
        new_person = person
        if case == "crossing" and x >= 94:
            new_person = (person[0], min(goal + 27, person[1] + 0.28))
        frames.append(
            dict(
                time=round(k * 0.2, 2),
                pose=[round(v, 5) for v in state],
                person=person,
                detections=candidates,
                hold=hold,
                v=actual_speed,
                steering=delta,
                truth=-degrees(rig.joint),
                estimate=angle,
                load=load,
                warnings=sorted(guard.warnings),
                trip=guard.trip,
            )
        )
        if k % 50 == 0:
            print(
                case, k, round(x, 2), round(y, 2), angle, load, guard.trip, flush=True
            )
        if guard.trip and max(rig.speed, actual_speed) < 0.01:
            status = guard.trip
            break
        if not guard.trip and not hold and remaining < 0.09 and max(rig.speed, actual_speed) < 0.01:
            status = "ARRIVED"
            break
        ramp = 0.20 if case == "load" and k < 10 else 0.45
        new = rig.advance(target, delta, new_person, ramp=ramp)
        actual_speed = hypot(new[0] - x, new[1] - y) / 0.2
        gap = sweep(state, new, objects, (person, new_person))
        worst = min(worst, gap)
        if (
            hypot(
                rig.observed_person[0] - new_person[0],
                rig.observed_person[1] - new_person[1],
            )
            > 0.02
        ):
            raise RuntimeError("worker pose failed to update")
        if gap[0] <= 0:
            status = "COLLISION"
            break
    error = hypot(nx - (GOAL - OFFSET - BAR), ny - goal)
    ok = status == expected and worst[0] > 0 and errors and max(errors) < 2
    if expected == "ARRIVED":
        ok = (
            ok
            and error < 0.4
            and abs(degrees(a)) < 1.5
            and hypot(x - GOAL, y - goal) < 0.4
        )
    if case == "crossing":
        ok = ok and stopped and crossing.seen and not crossing.hold
    if case == "blind":
        ok = ok and next((f["time"] for f in frames if f["trip"]), None) == 8.0 and angle is None
    if case in ("angle", "load"):
        ok = ok and any(expected in f["warnings"] and not f["trip"] for f in frames)
    return dict(
        report,
        result=status,
        passed=bool(ok),
        clearance=worst,
        stoppedForWorker=stopped,
        noseError=error,
        headingError=abs(degrees(a)),
        maxAngleError=max(errors, default=None),
        peakKN=max(f["load"] for f in frames),
        maxAngle=max(abs(f["truth"]) for f in frames),
    )


if __name__ == "__main__":
    case, root, data = sys.argv[1:]
    result = run(case, Path(root), Path(data))
    (Path(root) / case / "run.json").write_text(json.dumps(result, allow_nan=False))
    print(
        {k: v for k, v in result.items() if k not in ("objects", "frames")}, flush=True
    )
    sys.exit(0 if result["passed"] else 1)

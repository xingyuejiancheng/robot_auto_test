"""Closed-loop towing trial. Run from the repository root as a module."""

from pathlib import Path
from math import degrees, hypot, radians
from contextlib import ExitStack
import sys
import json
from ..adapters.world import world, OFFSET, STEP
from ..algorithms.planning import GOAL, STANDS, apron, path_at, plan, sweep
from ..algorithms.safety import Crossing, Guard
from ..algorithms.perception import Fusion

CASES = {
    "arrival": ("A12", "ARRIVED"),
    "crossing": ("B07", "ARRIVED"),
    "closed": ("A12", "BLOCKED"),
    "load": ("A12", "LOAD"),
    "angle": ("B07", "ANGLE"),
    "blind": ("A12", "SENSOR"),
}


def run(case, root, data):
    import os, uuid

    os.environ["GZ_PARTITION"] = "airport_" + uuid.uuid4().hex
    with ExitStack() as stack:
        return mission(stack, case, root, data)


def mission(stack, case, root, data):
    from ..adapters.physics import Rig
    from ..adapters.navigation import Navigation
    import cv2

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
        vehicle="towbarless",
        controller="Nav2 FollowPath / TowController",
    )
    if not route:
        return dict(report, result="BLOCKED", passed=expected == "BLOCKED")
    rig = Rig(file, person)
    stack.callback(rig.close)
    fusion = Fusion()
    nav = Navigation(out, objects)
    stack.callback(nav.close)
    nav.start([path_at(i * 0.5, goal, route) for i in range(int(GOAL * 2) + 1)])
    arrived = False
    confirmations = 0
    true_confirmations = 0
    false_confirmations = 0
    best_image = -1

    def save_frame(hits, frame):
        img = frame[:, :, ::-1].copy()
        for hit in hits:
            l, u, r, d = hit["box"]
            cv2.rectangle(img, (l, u), (r, d), (10, 255, 60), 1)
            cv2.putText(
                img,
                "worker" if hit["score"] > 0 else "object",
                (l, max(14, u - 7)),
                0,
                0.45,
                (10, 255, 60),
                1,
            )
        cv2.imwrite(str(out / "camera.png"), img)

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
        # The locked nose wheels align with the tug. Encoder resolution 0.1 degree.
        angle = round(-degrees(rig.joint), 1)
        errors.append(abs(angle - degrees(t - a)))
        load = rig.peak / 1000
        now = rig.tick * STEP
        # Drop the camera message at the input boundary to exercise fail-closed handling.
        rgb = None if case == "blind" and k >= 40 else rig.rgb
        stale = (
            not rgb
            or not rig.scan
            or abs(now - rig.stamp) > 0.12
            or abs(now - rgb[0]) > 0.23
            or abs(rig.scan[0] - rgb[0]) > 0.015
        )
        guard.update(angle, load, stale)
        candidates, hits = (
            ([], [])
            if stale
            else fusion.project(rig.sensor_pose, rig.scan, rgb[1], objects)
        )
        confirmed = [p["position"] for p in hits if p["score"] > 0]
        if confirmed:
            confirmations += 1
            # Truth is only consulted for scoring and choosing a review frame.
            matched = any(
                hypot(px - person[0], py - person[1]) < 0.85 for px, py in confirmed
            )
            true_confirmations += int(matched)
            false_confirmations += sum(
                hypot(px - person[0], py - person[1]) >= 0.85 for px, py in confirmed
            )
            score = max(h["score"] for h in hits)
            if matched and score > best_image:
                best_image = score
                save_frame(hits, rgb[1])
                (out / "scan.json").write_text(
                    json.dumps(
                        dict(
                            stamp=rig.scan[0],
                            angleMin=rig.scan[1],
                            step=rig.scan[2],
                            ranges=[r if 0 < r <= 45 else None for r in rig.scan[3]],
                            detections=hits,
                        )
                    )
                )
        elif k == 0 and not stale:
            save_frame([], rgb[1])
        # Stop even on unclassified obstacles. Release requires a clear crossing.
        hold = crossing.update(candidates, x, goal)
        if hold and max(rig.speed, actual_speed) < 0.01:
            stopped = True
        if not guard.trip and not arrived:
            command, delta, arrived = nav.control(
                state[:3], radians(-angle), actual_speed, candidates
            )
        else:
            command, delta = 0.0, last
        last = delta
        target = guard.limit(command, delta, rig.speed, state, objects, GOAL, hold)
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
                truth=degrees(t - a),
                camera=hits,
                command=command,
                sensorTime=None if stale else rgb[0],
                estimate=angle,
                load=load,
                warnings=sorted(guard.warnings),
                trip=guard.trip,
            )
        )
        if k % 25 == 0:
            print(
                case, k, round(x, 2), round(y, 2), angle, load, guard.trip, flush=True
            )
        if guard.trip and max(rig.speed, actual_speed) < 0.01:
            status = guard.trip
            break
        if (
            not guard.trip
            and not hold
            and arrived
            and max(rig.speed, actual_speed) < 0.01
        ):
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
    error = hypot(nx - (GOAL - OFFSET), ny - goal)
    ok = status == expected and worst[0] > 0 and errors and max(errors) < 2
    if expected == "ARRIVED":
        ok = (
            ok
            and error < 0.4
            and abs(degrees(a)) < 1.5
            and hypot(x - GOAL, y - goal) < 0.4
        )
    if case == "crossing":
        ok = (
            ok
            and stopped
            and true_confirmations >= 3
            and crossing.seen
            and not crossing.hold
        )
    if case == "blind":
        ok = (
            ok and next((f["time"] for f in frames if f["trip"]), None) == 8.0 and stale
        )
    if case in ("angle", "load"):
        ok = ok and any(expected in f["warnings"] and not f["trip"] for f in frames)
    return dict(
        report,
        result=status,
        nav2Succeeded=arrived,
        commands=nav.count,
        confirmedFrames=confirmations,
        workerFrames=true_confirmations,
        falseDetections=false_confirmations,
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

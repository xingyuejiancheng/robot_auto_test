"""Closed-loop Gazebo pushback trials. Pose truth supplies simulated RTK, stop checks and scoring."""
from dataclasses import asdict
from math import cos, degrees, hypot, isfinite, sin, sqrt
import json

from ..adapters.rtk import SimulatedRTK
from ..adapters.world import STEP, world
from ..algorithms.pushback import (
    CASES, Controller, STEP_M, brake_risk, initial, main_gear, obstacles, mission_route, AUTO_CASE,
)
from ..algorithms.planning import sweep
from ..algorithms.rtk import Receiver, train_state
from ..algorithms.safety import Guard, detect
from ..algorithms.tracking import Tracker
from ..algorithms.vehicle import OFFSET


def tail_points(scan, state):
    """Return world points in the protective field behind/alongside the tail."""
    _, start, inc, ranges = scan
    x, y, a = state[6:]
    points = []
    for i, distance in enumerate(ranges):
        if not isfinite(distance) or not .1 < distance < 40:
            continue
        angle = start + i * inc
        dx, dy = distance*cos(angle), distance*sin(angle)
        # Engine nacelles intersect this scan plane. Mask only their own footprint.
        if abs(33 + dx - 9.6) <= 2.8 and abs(dy) <= 6.8:
            continue
        if -26 < dx < 18 and abs(dy) < 22 and (dx > -1 or abs(dy) > 6):
            points.append((x-(33+dx)*cos(a)+dy*sin(a), y-(33+dx)*sin(a)-dy*cos(a)))
    return points


def in_field(point, state):
    x, y, a = state[6:]
    dx, dy = point[0]-x, point[1]-y
    back = -dx*cos(a)-dy*sin(a)
    side = abs(-dx*sin(a)+dy*cos(a))
    return (32 < back < 47 and side < 10) or (7 < back <= 32 and 6 < side < 19)


def update_crossing(pending, tracks, state):
    """P07 crosses south to north. Loss of the track never grants clearance."""
    for track in tracks:
        if track.misses:
            continue
        if track.y - state[7] > 20:
            pending.discard(track.id)
        elif any(in_field(track.predict(t), state) for t in (0, .5, 1)):
            pending.add(track.id)


def forward_blocked(scan):
    _, start, step, ranges = scan
    return any(.1 < d < 10 and 0 < d*cos(start+i*step) < 8
               and abs(d*sin(start+i*step)) < 2 for i, d in enumerate(ranges))


def mission(stack, case, root, data, handling):
    from ..adapters.physics import Rig

    start = initial(case)
    legs, goal = mission_route(case)
    objects = obstacles(case)
    expected = "FOLD" if case == "p08" else "ARRIVED"
    person = (91., -20.) if case == "p07" else (10., 70.)
    out = root / case
    file = world(data, out, objects, person, start=start)
    capture = handling(out, "capture")
    rig = Rig(file, person, pushback=True)
    stack.callback(rig.close)
    source, rx = SimulatedRTK(), Receiver()
    trace = stack.enter_context((out / "rtk.jsonl").open("w"))
    guard = Guard(angles=(5, 10) if case == "p08" else (15, 32))
    controller = Controller()
    tracker = Tracker()
    pending = set()
    frames, errors = [], []
    segment = index = settled = clear = 0
    speed = delta = 0.
    status = "TIMEOUT"
    hold = stopped = False
    worst = None
    budget = 1800 if case == AUTO_CASE else 950
    for k in range(budget):
        now = rig.tick*STEP
        truth = rig.state
        fixes = []
        for stamp, pose in ((now-.1, rig.sensor_pose), (now, truth)):
            gga, hdt = source.sample(stamp, pose)
            msg = dict(gga=gga, hdt=hdt, stamp=stamp, heading_stamp=stamp, now=now)
            print(json.dumps(msg), file=trace)
            fixes.append(rx.fix(**msg))
        scan_fix, fix = fixes
        errors.append(hypot(fix[0]-truth[0], fix[1]-truth[1]))
        angle = round(-degrees(rig.joint + start[8]), 1)
        state = train_state(fix, angle, OFFSET)
        scan = rig.tail
        # Scans arrive on the 5 Hz grid, 100 ms before the control sample.
        stale = (not scan or abs(now-.1-scan[0]) > .015 or abs(now-rig.stamp) > .12)
        scan_angle = round(-degrees(rig.sensor_joint + start[8]), 1)
        scan_state = train_state(scan_fix, scan_angle, OFFSET)
        load = rig.peak/1000
        guard.update(angle, load, stale)
        direction, path = legs[segment]
        index = min(range(index, min(len(path), index+8)),
                    key=lambda j: hypot(path[j][0][0]-fix[0], path[j][0][1]-fix[1]))
        remaining = STEP_M*(len(path)-1-index)
        points = tail_points(scan, scan_state) if not stale else []
        tracks = tracker.update(detect(points, objects))
        blocked = any(in_field(p, state) for p in points)
        blocked |= any(in_field(t.predict(dt), state) for t in tracks for dt in (0, .5, 1))
        if case == "p07":
            update_crossing(pending, tracks, state)
            blocked |= bool(pending)
        if direction > 0:
            guard.update(angle, load, not rig.scan or abs(now-rig.scan[0]) > .23)
            blocked |= bool(rig.scan and forward_blocked(rig.scan))
        clear = 0 if blocked else clear+1
        hold = blocked or (hold and clear < 4)
        if hold and abs(speed) < .01:
            stopped = True
        steer, prediction = controller.solve(state, path, index, direction, delta)
        if steer is None:
            guard.trip = guard.trip or "FOLD"
        elif not guard.trip:
            delta = steer
        guard.trip = guard.trip or brake_risk(
            state, direction, max(abs(rig.speed), abs(rig.encoder)), delta, objects,
            guard.limits["ANGLE"][1])
        command = direction * min(1.6, sqrt(1.0*remaining), remaining)
        target = direction * min(abs(command), 1. if guard.warnings else 1.6)
        if guard.trip or hold:
            target = 0.
        rest = max(abs(rig.speed), abs(rig.encoder), abs(speed)) < .01
        settled = settled+1 if rest and remaining == 0 and not hold else 0
        frame = dict(time=round(.2*k, 2), pose=truth, fix=fix, rtkReason=None,
                     encoder=rig.encoder, people=[rig.observed_person], tracks=[asdict(t) for t in tracks],
                     pending=sorted(pending), detections=points[::8], camera=[],
                     sensorTime=None if stale else scan[0], hold=hold, v=speed,
                     command=command, target=target, steering=delta, frontAngles=rig.front_angles,
                     estimate=angle, truth=degrees(truth[2]-truth[8]), load=load,
                     warnings=sorted(guard.warnings), trip=guard.trip, direction=direction,
                     leg=segment, prediction=prediction, remaining=remaining,
                     mainError=hypot(*(a-b for a,b in zip(main_gear(state), main_gear(path[index][0])))))
        frames.append(frame)
        if k % 30 == 0:
            print(case, k, index, angle, frame["truth"], remaining, guard.trip, flush=True)
        if guard.trip and rest:
            status = guard.trip
            break
        if settled >= 4:
            if segment == len(legs)-1:
                status = "ARRIVED"
                break
            segment += 1
            index = settled = 0
        if k == budget-1:
            break
        if case == "p07":
            person = (91., min(28., -20.+.25*(k+1)))
        new = rig.advance(target, delta, person, ramp=.35)
        speed = ((new[0]-truth[0])*cos(truth[2]) + (new[1]-truth[1])*sin(truth[2]))/.2
        gap = sweep(truth, new, objects, (frame["people"][0], rig.observed_person))
        frame["sweep"] = gap
        worst = gap if worst is None else min(worst, gap)
        if gap[0] <= 0:
            status = "COLLISION"
            break

    final = rig.state
    if case == AUTO_CASE and status == "ARRIVED":
        from ..algorithms.routing import Stand
        if not Stand(*goal[:3]).matches(final):
            status = "MISSED"
    nose = hypot(final[6]-goal[6], final[7]-goal[7])
    heading = abs(degrees(final[8]-goal[8]))
    rear = hypot(final[0]-goal[0], final[1]-goal[1])
    discrepancy = max(abs(f["truth"]-f["estimate"]) for f in frames)
    passed = status == expected and worst is not None and worst[0] > 0 and discrepancy < 2
    if expected == "ARRIVED":
        passed = passed and nose < .4 and rear < .4 and heading < 1.5 and not hold
    if case == "p07":
        passed = passed and stopped and any(f["pending"] for f in frames)
        passed = passed and sum(f["hold"] and not prev["hold"]
                                for prev, f in zip(frames, frames[1:])) == 1
    if case == "p08":
        passed = passed and any(f["warnings"] and not f["trip"] for f in frames)
    end = dict(endPose=final, endTime=round(.2*(k+1), 2)) if "sweep" in frames[-1] else {}
    return dict(case=case, title=CASES.get(case, "自动规划横向移位"), stand=case.upper(), goal=goal[:2],
                goalPose=goal, objects=objects, route=None, rejected=[], expected=expected,
                controller="Pushback MPPI", pushback=True, captureState=capture,
                reference=[s[:2] for _,path in legs for s,_ in path[::5]],
                gearReference=[main_gear(s) for _,path in legs for s,_ in path[::5]],
                frames=frames, passed=passed, result=status, limits=guard.limits,
                rtkRms=sqrt(sum(e*e for e in errors)/len(errors)), clearance=worst,
                noseError=nose, headingError=heading, rearError=rear, maxAngleError=discrepancy,
                peakKN=max(f["load"] for f in frames), commands=len(frames),
                maxAngle=max(abs(f["truth"]) for f in frames), stoppedForWorker=stopped, **end)

"""Autonomous stand service in one Harmonic server from approach through retreat."""

import argparse
import json
import os
from dataclasses import asdict
from math import cos, degrees, hypot, isfinite, radians, sin
from pathlib import Path
from uuid import uuid4

from ..adapters.rtk import SimulatedRTK
from ..adapters.stand_world import CAM_X, FOV, TAG_X, TAIL, world
from ..algorithms.planning import INITIAL, move, sweep
from ..algorithms.pushback import brake_risk
from ..algorithms.routing import Stand, wrap
from ..algorithms.rtk import Receiver, train_state
from ..algorithms.safety import Guard
from ..algorithms.stand_control import Pilot, TailWatch, docking
from ..algorithms.vehicle import OFFSET
from .stand_verify import verify


def write_frame(out, name, image):
    import cv2

    if not cv2.imwrite(str(out / name), image[:, :, ::-1]):
        raise OSError(name)
    return name


def simulate(rig, goal, closure, crossing, fault, out, obstacles=()):
    source, rx = SimulatedRTK(), Receiver()
    watch = TailWatch()
    guard = Guard()
    frames, plans, objects = [], [], list(obstacles)
    pilot = None
    phase = "APPROACH"
    entered = rig.now
    settled = 0
    steer = 0.0
    replan = False
    started = released = finish = None
    old = rig.state
    old_person = rig.observed
    best = 0
    closed = False
    last_capture = -5
    for k in range(3000):
        now, state = rig.now, rig.state
        dx, dy = state[0] - old[0], state[1] - old[1]
        speed = (dx * cos(old[2]) + dy * sin(old[2])) / 0.2
        stopped = (
            max(
                abs(speed),
                abs(rig.speed),
                abs(rig.encoder),
                hypot(state[6] - old[6], state[7] - old[7]) / 0.2,
            )
            < 0.012
        )
        age = now - entered
        v, next_phase = 0.0, None
        contact = {
            side: sorted(
                key for (s, key), t in rig.contacts.copy().items() if side == s and 0 <= now - t < 0.05
            )
            for side in "LR"
        }
        down = all("ground_c" in c for c in contact.values())
        both = all(any(p.startswith("pad") for p in c) for c in contact.values())
        supported = any(any(p.startswith("pad") for p in c) for c in contact.values())
        locked = (
            both
            and 0.155 < rig.height < 0.20
            and min(rig.slides[:2]) > 0.54
            and hypot(state[3] - state[6], state[4] - state[7]) < 0.04
        )
        angle = degrees(rig.joint)
        gga, hdt = source.sample(
            now, state, fault == "rtk" and started is not None and now - started > 3
        )
        try:
            fix = rx.fix(gga, hdt, now, now, now)
        except ValueError:
            guard.trip = guard.trip or "RTK"
            fix = None
        if fault == "blind" and started is not None and now - started >= 3:
            rig.drop_rgb = True
        stale = not rig.fresh()
        guard.update(angle, rig.peak / 1000, stale)
        frame = {
            "t": now,
            "phase": phase,
            "state": state,
            "estimate": fix,
            "nmea": [gga, hdt],
            "speed": speed,
            "encoder": rig.encoder,
            "height": rig.height,
            "slides": rig.slides,
            "contact": contact,
            "angle": angle,
            "load": rig.peak / 1000,
            "person": rig.observed,
            "wall": getattr(rig, "wall", None),
            "stopped": stopped,
            "warnings": sorted(guard.warnings),
            "scannerTime": rig.scan[0] if rig.scan else None,
            "tagTime": rig.dock[0] if rig.dock else None,
            "pitch": rig.pitch,
            "cameraTime": rig.rgb[0] if rig.rgb else None,
            "forceTime": rig.stamp,
        }
        if getattr(rig, "airport", False):
            frame.update(bodies=rig.bodies, wheels=rig.wheel_angles)
            capture = rig.overview
            if capture is not None and capture[0] - last_capture >= 4.99:
                last_capture = capture[0]
                frame["observer"] = [last_capture, write_frame(out, f"gazebo-{last_capture:06.1f}.png", capture[1])]
        # The world event is independent of the planner. Keep the closed area in
        # both the scene and the planning map through release and departure.
        if closure and not closed and phase == "PUSH" and hypot(*state[:2]) > 6:
            closed = True
            objects.append(closure)
            rig.deploy = closure[1:3]
            replan = True
        if objects or started is not None:
            frame["gap"] = sweep(old, state, objects, (old_person, rig.observed))
            if frame["gap"][0] <= 0:
                guard.trip = guard.trip or "COLLISION"
        old, old_person = state, rig.observed
        if not guard.trip:
            if phase == "APPROACH":
                tag = docking(rig.dock[1], FOV, CAM_X, TAG_X)
                frame["tag"] = tag
                if k == 0:
                    write_frame(out, "approach.png", rig.dock[1])
                if not tag or abs(tag["lateral"]) > 0.035:
                    guard.trip = "VISION"
                else:
                    v = -min(0.95, max(-0.1, 0.9 * tag["gap"]))
                    if abs(tag["gap"]) < 0.003:
                        v = 0.0
                        if stopped and down:
                            next_phase = "CLAMP"
                            write_frame(out, "aligned.png", rig.dock[1])
            elif phase == "CLAMP":
                rig.close_to = 0.555
                if down and stopped and min(rig.slides[:2]) > 0.55:
                    next_phase = "LIFT"
            elif phase == "LIFT":
                rig.brake = False
                # Compensate sag under the nose load with measured lift feedback.
                rig.lift = min(0.228, rig.slides[2] + 0.019 + min(0.06, 0.18 - rig.height))
                if stopped and locked and abs(rig.height - 0.18) < 0.009:
                    next_phase = "PUSH"
            elif phase == "PUSH":
                if started is None:
                    started = now
                if crossing:
                    rig.person = (-49.0, min(55.0, -18 + 1.6 * (now - started + 0.2)))
                est = train_state(fix, angle, OFFSET)
                seen = watch.update(rig.sensor_pose, TAIL, rig.scan, rig.rgb[1], objects)
                frame["vision"] = seen
                for hit in seen["hits"]:
                    if hit["score"] > best:
                        best = hit["score"]
                        snapshot = {
                            "t": rig.rgb[0],
                            "hit": hit,
                            "sensorPose": rig.sensor_pose,
                            "image": write_frame(out, "worker.png", rig.rgb[1]),
                            "scan": [
                                rig.scan[0],
                                rig.scan[1],
                                rig.scan[2],
                                [x if isfinite(x) else None for x in rig.scan[3]],
                            ],
                        }
                        (out / "worker.json").write_text(json.dumps(snapshot))
                if not locked or abs(wrap(state[2] - state[8] - rig.joint)) > radians(2):
                    guard.trip = "LOCK_LOST"
                hold = seen["hold"]
                if (pilot is None or replan) and stopped and not hold and not guard.trip:
                    pilot = Pilot(est, goal, objects)
                    plans.append(
                        {
                            "t": now,
                            "start": est,
                            "goal": asdict(goal),
                            "objects": objects.copy(),
                            "steps": pilot.steps,
                        }
                    )
                    replan = False
                    print("PLAN", round(now, 1), [d for d, _ in pilot.legs], len(pilot.steps or []))
                    if not pilot.legs:
                        guard.trip = "BLOCKED"
                if pilot is not None and not replan and not guard.trip:
                    v, steering = pilot.command(est, steer, stopped, hold)
                    frame.update(leg=pilot.leg, index=pilot.index, direction=pilot.legs[pilot.leg][0])
                    if steering is None:
                        guard.trip = "FOLD"
                    else:
                        steer = steering
                    if pilot.done:
                        if goal.matches(state):
                            next_phase = "LOWER"
                        else:
                            guard.trip = "MISSED"
                frame.update(replan=replan, plan=len(plans), hold=hold)
                if abs(v) > 1.0 and guard.warnings:
                    v = 1.0 if v > 0 else -1.0
                motion = speed if abs(speed) > 0.05 else v
                guard.trip = guard.trip or brake_risk(
                    est, -1 if motion < 0 else 1, max(abs(rig.speed), abs(speed)), steer, objects, 32
                )
            elif phase == "LOWER":
                rig.lift = 0.0
                if down and not supported and rig.slides[2] < 0.003 and stopped:
                    rig.brake = True
                    next_phase = "OPEN"
            elif phase == "OPEN":
                rig.close_to = 0.0
                if down and not supported and max(rig.slides[:2]) < 0.005 and stopped:
                    if not goal.matches(state):
                        guard.trip = "MISSED"
                    else:
                        released = state
                        next_phase = "RETREAT"
            elif phase == "RETREAT":
                distance = (fix[0] - released[0]) * cos(goal.yaw) + (fix[1] - released[1]) * sin(
                    goal.yaw
                )
                if (
                    not down
                    or supported
                    or hypot(state[6] - released[6], state[7] - released[7]) > 0.05
                ):
                    guard.trip = "RELEASE_FAULT"
                elif (
                    sweep(state, (*move(state, max(0, 8.0 - distance), 0.0)[:6], *state[6:]), objects)[
                        0
                    ]
                    < 0.5
                ):
                    guard.trip = "CLEARANCE"
                elif distance < 7.96:
                    v = min(1.0, 8.0 - distance)
                elif stopped:
                    next_phase = "COMPLETE"
        if age > (505 if phase == "PUSH" else 35) or now > 580:
            guard.trip = guard.trip or "TIMEOUT"
        if guard.trip:
            v, next_phase = 0.0, None
            if phase in ("LIFT", "LOWER"):
                rig.lift = rig.ref
            if stopped:
                finish = guard.trip
        # Only a normal manoeuvre can soften braking. A hold, map update or
        # protection trip always uses the full braking rate.
        rig.deceleration = 0.8
        if phase == "PUSH" and pilot and not (guard.trip or replan or frame.get("hold")):
            rig.deceleration = pilot.service_braking
        frame["deceleration"] = rig.deceleration
        settled = settled + 1 if next_phase else 0
        frame.update(command=v, steering=steer, trip=guard.trip, brake=rig.brake)
        frames.append(frame)
        if k % 25 == 0 or settled == 3 or finish:
            print(
                round(now, 1),
                phase,
                [round(p, 3) for p in state[:3]],
                round(speed, 3),
                round(rig.height, 4),
                round(angle, 2),
                round(rig.peak / 1000, 2),
                frame.get("hold"),
                [round(z, 3) for z in rig.slides],
                guard.trip,
            )
        if settled == 3:
            phase, entered, settled = next_phase, now, 0
            if phase == "COMPLETE":
                finish = phase
        if finish:
            break
        rig.advance(v, steer)
    return {
        "result": finish or "TIMEOUT",
        "goal": asdict(goal),
        "reference": "rear axle",
        "obstacles": obstacles,
        "closure": closure,
        "crossing": crossing,
        "fault": fault,
        "plans": plans,
        "frames": frames,
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--target", type=float, nargs=3, default=(-95.0, -35.0, 45.0))
    parser.add_argument("--apron", action="store_true", help="Use the A12 terminal, surveyed occupancy and observer camera")
    parser.add_argument("--gap", type=float, default=6.0)
    parser.add_argument("--closure", type=float, nargs=4)
    parser.add_argument("--obstacle", type=float, nargs=4, action="append", default=[])
    parser.add_argument("--crossing", action="store_true")
    parser.add_argument("--fault", choices=("rtk", "blind", "marker"))
    parser.add_argument("--out", type=Path, default=Path("results/stand"))
    args = parser.parse_args()
    os.environ["GZ_PARTITION"] = "stand_" + uuid4().hex
    from ..adapters.stand_rig import StandRig

    goal = Stand(*args.target[:2], radians(args.target[2]))
    closure = ("road", *args.closure) if args.closure else None
    objects = [("fixed" + str(i), *values) for i, values in enumerate(args.obstacle)]
    airport = None
    extra = list(objects)
    if args.apron:
        from ..adapters.apron import obstacles
        from ..assets import prepare
        airport = prepare()
        objects.extend(obstacles())
    if not 2 <= args.gap <= 12 or hypot(goal.x, goal.y) > 270:
        parser.error("Use a gap of 2–12 m and a target within 270 m")
    for rectangle in args.obstacle + ([args.closure] if args.closure else []):
        if not all(map(isfinite, rectangle)) or min(rectangle[2:]) <= 0:
            parser.error("Expected finite x y length width and positive sizes")
    initial = (*move(INITIAL, args.gap, 0.0)[:6], *INITIAL[6:])
    if objects and sweep(initial, INITIAL, objects)[0] < 0.5:
        parser.error("Obstacle in the initial approach envelope")
    person = (-49.0, -18.0) if args.crossing else (320.0, 320.0)
    args.out.mkdir(parents=True, exist_ok=True)
    request = {
        "goal": asdict(goal),
        "gap": args.gap,
        "crossing": args.crossing,
        "closure": closure,
        "obstacles": objects,
        "fault": args.fault,
    }
    if args.apron:
        request["apron"] = "A12"
    (args.out / "request.json").write_text(json.dumps(request, indent=2))
    sdf = world(args.out, args.gap, person, closure, extra, args.fault != "marker", airport)
    rig = StandRig(sdf, person, args.apron)
    try:
        run = simulate(rig, goal, closure, args.crossing, args.fault, args.out, objects)
    finally:
        rig.close()
    (args.out / "run.json").write_text(json.dumps(run, allow_nan=False))
    metrics = verify(run, goal)
    (args.out / "metrics.json").write_text(json.dumps(metrics, indent=2, allow_nan=False))
    print("RESULT", run["result"], metrics)
    return int(run["result"] != "COMPLETE")


if __name__ == "__main__":
    raise SystemExit(main())

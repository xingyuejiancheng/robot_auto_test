"""Continuous straight-lane trial. SI units, one MuJoCo world, no pose resets."""
import argparse
import json
from pathlib import Path
from math import isfinite
import mujoco as mj
from ..adapters.cycle import model_xml
from ..algorithms.vehicle import LIFT, MAIN


def limit(x, bound):
    return max(-bound, min(bound, x))


def simulate(gap=8., distance=12., fault=None):
    if not all(map(isfinite, (gap, distance))) or not (2 <= gap <= 15 and 2 <= distance <= 25):
        raise ValueError("Expected initial gap 2–15 m and push distance 2–25 m")
    model = mj.MjModel.from_xml_string(model_xml(gap))
    data = mj.MjData(model)
    mj.mj_forward(model, data)
    goal = -distance  # independent nose-wheel centre in world X
    phase = "APPROACH"
    result = None
    trace, transitions = [], []
    deck = jaw = stable = 0.
    entered = 0.
    dt = model.opt.timestep
    released = None
    peak = 0.
    for tick in range(int(160/dt)):
        now = data.time
        _, _, _, height, left, right = data.qpos
        av, omega, v, vz, vl, vr = data.qvel
        nose, _, z = data.geom("left").xpos
        cup = data.body("deck").xpos[0]
        error = nose-cup
        supported, grounded = set(), set()
        for contact in data.contact:
            a, b = (model.geom(i).name for i in contact.geom)
            for tyre in ("left", "right"):
                if tyre in (a, b):
                    (grounded if "ground" in (a, b) else supported).add(tyre)
        both = len(supported) == 2
        down = len(grounded) == 2
        stopped = max(abs(av), abs(v), abs(omega)*MAIN) < .008
        locked = both and not grounded and abs(z-.33-LIFT) < .012 and min(left, right) > .53
        speed = 0.
        ready = False
        age = now-entered
        if phase == "APPROACH":
            speed = limit(error*.9, 1.)
            ready = abs(error) < .008 and stopped and down
            following = "CLAMP"
        elif phase == "CLAMP":
            jaw = min(.555, jaw+dt*.22)
            ready = min(left, right) > .55 and abs(error) < .012 and stopped
            following = "LIFT"
        elif phase == "LIFT":
            deck = min(.21, deck+dt*.045)
            ready = locked and stopped and abs(vz) < .002 and deck >= .21
            following = "PUSH"
        elif phase == "PUSH":
            if not locked or abs(error) > .03:
                result = "LOCK_LOST"
            else:
                speed = limit((goal-nose)*.55, .9)
                ready = abs(goal-nose) < .025 and stopped
            following = "LOWER"
        elif phase == "LOWER":
            deck = max(0., deck-dt*.045)
            ready = down and not supported and height < .003 and stopped
            following = "OPEN"
        elif phase == "OPEN":
            jaw = max(0., jaw-dt*.22)
            ready = down and not supported and max(left, right) < .005 and stopped
            following = "RETREAT"
        elif phase == "RETREAT":
            if not down or supported or abs(nose-released) > .02:
                result = "RELEASE_FAULT"
            else:
                speed = 0. if abs(goal+8.-cup) < .012 else limit((goal+8.-cup)*.9, 1.)
                ready = stopped and cup-nose > 7.95 and abs(goal-nose) < .04
            following = "COMPLETE"
        if phase in ("CLAMP", "OPEN") and age > 4 and not ready:
            result = result or "JAW_FAULT"
        if age > 55 or now > 157:
            result = result or "TIMEOUT"
        if result:
            speed = 0.
        force = limit((speed-v)*85000., 16000.)
        # Ground brake on the main gear except during the coupled manoeuvre.
        brake = 0. if phase in ("LIFT", "PUSH") and not result else limit(-av*500000, 50000)
        lift = limit((deck-height)*8e6 - vz*90000 + 560*9.81, 130000)
        lf = limit((jaw-left)*200000 - vl*1500, 8000)
        rf = limit((jaw-right)*200000 - vr*1500, 8000)
        if fault == "jam":
            rf = 0.
        if fault == "stuck" and phase == "OPEN":
            rf = 0.
        data.qfrc_applied[:] = brake, 0., force, lift, lf, rf
        peak = max(peak, abs(lift))
        stable = stable+dt if ready and not result else 0.
        if tick % 50 == 0 or stable >= .4 or result:
            trace.append(dict(t=now, phase=phase, nose=nose, z=z, cup=cup,
                              q=data.qpos.tolist(), v=data.qvel.tolist(), force=data.qfrc_applied.tolist(),
                              supported=sorted(supported), grounded=sorted(grounded), speed=speed))
        if result:
            if stopped:
                break
        elif stable >= .4:
            transitions.append([now, phase, following])
            phase, entered, stable = following, now, 0.
            if phase == "RETREAT":
                released = nose
            if phase == "COMPLETE":
                result = phase
                break
        mj.mj_step(model, data)
        mj.mj_forward(model, data)
    return dict(result=result or "TIMEOUT", goal=goal, fault=fault, initialGap=gap, engine=mj.__version__,
                peakLiftForce=peak, transitions=transitions, trace=trace)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--gap", type=float, default=8.)
    parser.add_argument("--distance", type=float, default=12.)
    parser.add_argument("--out", type=Path, default=Path("results/cycle"))
    parser.add_argument("--fault", choices=["jam", "stuck"])
    args = parser.parse_args()
    run = simulate(args.gap, args.distance, args.fault)
    args.out.mkdir(parents=True, exist_ok=True)
    (args.out/"model.xml").write_text(model_xml(args.gap))
    (args.out/"run.json").write_text(json.dumps(run, allow_nan=False))
    template = Path(__file__).parents[1]/"presentation"/"cycle.html"
    (args.out/"index.html").write_text(template.read_text().replace("__RUN__", json.dumps(run)))
    print(run["result"], run["transitions"], run["trace"][-1])
    return int(run["result"] != "COMPLETE")


if __name__ == "__main__":
    raise SystemExit(main())

"""Turn simulation or observed telemetry into comparable evidence.

The evaluator derives geometry and checks again from the trace. It does not
trust a producer's verdict, minimum clearance or aggregate metrics.
"""
from datetime import datetime, timezone
import hashlib
import json
import math
from pathlib import Path
import uuid

from simulation.airport.algorithms import freeplan
from simulation.airport.algorithms.planning import clearance, sweep
from simulation.airport.algorithms.vehicle import OFFSET

from .triage import diagnose

ROOT = Path(__file__).resolve().parents[1]
PRESETS = freeplan.PRESETS
EXPECTED = ("arrived", "blocked")
OUTCOMES = (*EXPECTED, "invalid", "unsafe", "timeout")
MAX_FRAMES = 7000
MAX_RECORD = 3 * 1024 * 1024


def engine_version():
    # Also identifies uncommitted algorithm edits / runs from ZIP releases.
    base = ROOT / "simulation/airport/algorithms"
    files = sorted(base.glob("*.py")) + [Path(__file__)]
    digest = hashlib.sha256()
    for path in files:
        digest.update(path.name.encode())
        digest.update(path.read_bytes().replace(b"\r\n", b"\n"))
    return f"{freeplan.VERSION}-{digest.hexdigest()[:9]}"


VERSION = engine_version()


def require(ok, error):
    if not ok:
        raise ValueError(error)


def label(s, limit=80):
    require(isinstance(s, str) and 0 < len(s.strip()) <= limit
            and s.isprintable() and len(s) <= limit, "文字字段为空、过长或包含控制字符")
    return s.strip()


def number(v, limit=1e6):
    require(type(v) in (int, float) and -limit <= v <= limit, "数值缺失或越界")
    return v


def strict_json(raw):
    def unique(pairs):
        d = dict(pairs)
        require(len(d) == len(pairs), "JSON 包含重复字段")
        return d

    def reject(_):
        raise ValueError("JSON 数值必须有限")

    try:
        data = json.loads(raw, parse_constant=reject, object_pairs_hook=unique)
        json.dumps(data, ensure_ascii=False, allow_nan=False).encode()
        return data
    except (RecursionError, UnicodeError, json.JSONDecodeError) as exc:
        raise ValueError("JSON 格式或字符无效") from exc


def scenario(value):
    require(isinstance(value, dict)
            and value.keys() <= {"start", "goal", "margin", "obstacles", "changes"},
            "场景只支持 start、goal、margin、obstacles、changes")
    return freeplan.sanitize(value)


def normalize_frame(f):
    require(isinstance(f, dict), "采样帧必须是对象")
    frame = {k: number(f.get(k), limit) for k, limit in
             (("t", 86400), ("x", 3000), ("y", 3000),
              ("yaw", 3600), ("airYaw", 3600), ("speed", 100))}
    require(frame["t"] >= 0, "时间不能为负")
    frame["plan"] = f.get("plan", 1)
    require(type(frame["plan"]) is int and 1 <= frame["plan"] <= 999, "路径编号无效")
    # An imported clearance is advisory. The same footprint is applied below.
    frame["clearance"] = None
    return frame


def normalize_events(items, frames, config):
    require(isinstance(items, list) and len(items) <= 256, "事件列表无效")
    last = -1
    events = []
    times = {f["t"] for f in frames}
    for ev in items:
        require(isinstance(ev, dict), "事件不是对象")
        t = number(ev.get("t"), 86400)
        require(t in times and t >= last, "事件必须按时间排序且与采样帧同戳")
        last = t
        e = dict(t=t, kind=label(ev.get("kind"), 32), message=label(ev.get("message"), 256))
        if e["kind"] == "change":
            index = ev.get("index")
            require(type(index) is int and 0 <= index < len(config["changes"]), "变化事件索引错误")
            e["index"] = index
        events.append(e)
    return events


def wrapped(deg):
    return (deg + 180) % 360 - 180


def vehicle(f, last):
    yaw = math.radians(f["yaw"])
    aircraft = math.radians(f["airYaw"])
    if last:
        yaw = last[2] + math.remainder(yaw - last[2], math.tau)
        aircraft = last[8] + math.remainder(aircraft - last[8], math.tau)
    x, y = f["x"], f["y"]
    hitch = (x - OFFSET * math.cos(yaw), y - OFFSET * math.sin(yaw))
    return (x, y, yaw, *hitch, yaw, *hitch, aircraft)


def box(item):
    return ("obstacle", item["x"], item["y"], item["w"], item["h"])


def assess(config, expected, trace, source, version, name):
    """Check a forward towing trace. Frame times start at zero, dimensions in SI."""
    name, version = label(name), label(version, 64)
    require(expected in EXPECTED, "期望终态应为 arrived 或 blocked")
    outcome = trace.get("outcome")
    require(outcome in OUTCOMES, "未知终态")
    samples = trace.get("frames")
    require(isinstance(samples, list) and len(samples) <= MAX_FRAMES, "帧数超出范围")
    frames = [normalize_frame(f) for f in samples]
    require(frames or source == "simulation", "导入记录不可为空")
    events = normalize_events(trace.get("events", []), frames, config) if frames else []
    checks = []

    def check(key, ok, detail):
        checks.append(dict(name=key, passed=bool(ok), detail=detail))

    check("任务终态", expected == outcome, f"期望 {expected}，实际 {outcome}")
    active = [box(o) for o in config["obstacles"]]
    changes = {e["t"]: [] for e in events if e["kind"] == "change"}
    for e in events:
        if e["kind"] == "change":
            changes[e["t"]].append(e["index"])
    injected = [i for indices in changes.values() for i in indices]
    require(len(set(injected)) == len(injected), "同一障碍不能注入两次")
    needed = len(config["changes"])
    gaps = []
    max_speed = 2.0
    lateral_ok = True
    distance = dt_max = bend = 0.0
    motion_ok = transitions_ok = True
    new_plans = 0
    prev = None
    for i, f in enumerate(frames):
        state = vehicle(f, prev)
        gap = None
        bend = max(bend, abs(wrapped(f["yaw"] - f["airYaw"])))
        if prev:
            old = frames[i-1]
            dt = f["t"] - old["t"]
            require(dt > 0, "时间戳必须严格递增")
            dt_max = max(dt_max, dt)
            ds = math.dist(prev[:2], state[:2])
            distance += ds
            angle = max(abs(state[j] - prev[j]) for j in (2, 8))
            course = (state[2] + prev[2]) / 2
            dx, dy = state[0]-prev[0], state[1]-prev[1]
            lateral_ok &= abs(dy*math.cos(course) - dx*math.sin(course)) <= .10 + .02*ds
            lateral_ok &= dx*math.cos(course) + dy*math.sin(course) >= -.05
            motion_ok &= ds <= 0.3 + max(abs(f["speed"]), abs(old["speed"])) * dt
            motion_ok &= abs(ds - dt * (f["speed"] + old["speed"]) / 2) <= 0.35 + .1*ds
            motion_ok &= angle <= math.radians(12)
            if f["plan"] != old["plan"]:
                new_plans += 1
                transitions_ok &= (f["plan"] == old["plan"] + 1 and abs(f["speed"]) <= .01
                                   and abs(old["speed"]) <= .01 and ds <= .01)
            # Reject discontinuities before requesting unbounded sweep subdivisions.
            if ds > 10 or angle > math.radians(25):
                motion_ok = False
            elif active:
                gap = sweep(prev, state, active)[0]
        motion_ok &= -.01 <= f["speed"] <= max_speed + .01
        for index in changes.get(f["t"], []):
            active.append(box(config["changes"][index]))
        if active:
            instant = clearance(state, active)[0]
            gap = instant if gap is None else min(gap, instant)
            gaps.append(gap)
        f["clearance"] = gap
        prev = state
    closest = min(gaps, default=None)
    duration = frames[-1]["t"] if frames else 0
    metrics = dict(distance=distance, minClearance=closest, duration=duration, replans=new_plans)
    check("采样连续", frames and frames[0]["t"] == 0 and dt_max <= 2.0
          and (source == "simulation" or len(frames) >= 2),
          f"{len(frames)} 帧，最大采样间隔 {dt_max:.2f} s")
    if frames:
        first, last = frames[0], frames[-1]
        for title, sample, target in [("起点", first, config["start"]), ("终点", last, config["goal"])]:
            err = math.hypot(sample["x"]-target[0], sample["y"]-target[1])
            turn = abs(wrapped(sample["yaw"]-target[2]))
            if title == "起点" or expected == "arrived":
                check(title + "位姿", err <= .4 and turn <= 1.5, f"位置误差 {err:.3f} m，航向误差 {turn:.2f}°")
        check("停车状态", abs(last["speed"]) <= .01, f'末速 {last["speed"]:.3f} m/s')
        check("运动一致性", motion_ok and lateral_ok and abs(first["speed"]) <= .01, "核对位移、前进速度与相邻帧朝向")
        check("路径切换", transitions_ok and first["plan"] == 1, f"停稳后切换路径，共 {new_plans} 次")
        check("车机夹角", bend <= 32.00001, f"最大 {bend:.2f}°，限值 32°")
        check("障碍注入", len(injected) == needed, f"实际 {len(injected)} / 计划 {needed}")
        check("全车组扫掠", closest is None or (closest > 0 and closest + 1e-6 >= config["margin"]),
              "无活动障碍" if closest is None else
              f'最小间隙下界 {closest:.2f} m，要求 {config["margin"]:.2f} m')
        if expected == "blocked":
            check("阻断证据", bool(active) and any(e["kind"] == "blocked" and e["t"] == duration for e in events),
                  "需有活动障碍和拒绝通行事件")
    run = dict(schema=1, id=uuid.uuid4().hex, name=name,
               created=datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
               source=source, version=version, config=config, expected=expected, outcome=outcome,
               frames=frames, events=events, metrics=metrics, checks=checks,
               passed=all(c["passed"] for c in checks))
    run["diagnosis"] = diagnose(run)
    return run


def run_case(config, expected, name="场景探索"):
    config = scenario(config)
    require(expected in EXPECTED, "期望终态应为 arrived 或 blocked")
    return assess(config, expected, freeplan.simulate(config), "simulation", VERSION, name)


def imported(value):
    require(isinstance(value, dict), "记录必须是 JSON 对象")
    source = value.get("source")
    require(source in ("hardware", "hil", "synthetic"), "导入来源应为 hardware、hil 或 synthetic")
    return assess(scenario(value.get("config")), value.get("expected"), value,
                  source, value.get("version"), value.get("name"))


def example():
    """Small, analytic test fixture with a constant-speed section and two ramps."""
    positions = [0, .25, 1, 2, 3, 4, 5, 5.75, 6]
    speeds = [0, .5, 1, 1, 1, 1, 1, .5, 0]
    return dict(source="synthetic", name="台架格式示例", version="fixture-1",
                config=dict(start=[0, 0, 0], goal=[6, 0, 0], obstacles=[], changes=[], margin=1.5),
                expected="arrived", outcome="arrived", events=[],
                frames=[dict(t=i, x=x, y=0, yaw=0, airYaw=0, speed=speeds[i], plan=1)
                        for i, x in enumerate(positions)])


def suite():
    traces = [run_case(PRESETS[k], expected, name) for k, expected, name in [
        ("detour", "arrived", "动态避障 · 停车重规划"),
        ("blocked", "blocked", "道路封闭 · 安全停车"),
        ("nominal", "arrived", "常规牵引 · 指定机位"),
    ]]
    fault = example()
    fault["name"] = "采样丢失 · 反例"
    del fault["frames"][3:6]
    fault["events"] = [dict(t=6, kind="gap", message="第 3 至 5 秒的三帧记录缺失")]
    return traces + [imported(fault)]

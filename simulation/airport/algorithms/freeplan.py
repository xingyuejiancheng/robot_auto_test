"""Bounded, forward-only, offline tow simulation. No devices, middleware or files."""

from dataclasses import dataclass
from heapq import heappop, heappush
from math import asin, atan, atan2, ceil, cos, degrees, hypot, pi, radians, sin, sqrt, tau

from .planning import PARTS, clearance, move, sweep
from .vehicle import BASE, OFFSET

VERSION = "tow-1"
RADIUS = 34.0
HALF_SPAN = max(part[4] for part in PARTS) / 2
STEP = 0.5
SPEED = 2.0
ACCEL = 1.0
MAX_FRAMES = 6800
SEARCH_BUDGET = 75000
PRESETS = {
    "nominal": dict(
        start=[0, -20, 15], goal=[180, 28, -15], margin=1.5,
        obstacles=[dict(x=52, y=-45, w=18, h=14), dict(x=92, y=48, w=24, h=10),
                   dict(x=157, y=-12, w=20, h=14)],
        changes=[],
    ),
    "detour": dict(
        start=[0, 0, 0], goal=[196, 0, 0], margin=1.5,
        obstacles=[dict(x=73, y=49, w=27, h=14), dict(x=120, y=-65, w=28, h=12)],
        changes=[dict(at=0.16, x=110, y=5, w=10, h=10)],
    ),
    "blocked": dict(
        start=[0, 0, 0], goal=[196, 0, 0], margin=1.5,
        obstacles=[dict(x=73, y=49, w=27, h=14), dict(x=120, y=-65, w=28, h=12)],
        changes=[dict(at=0.16, x=110, y=0, w=8, h=174)],
    ),
}


def _number(x, low, high):
    if type(x) not in (float, int) or not low <= x <= high:
        raise ValueError("number out of range")
    return float(x)


def _pose(p):
    if not isinstance(p, list) or len(p) != 3:
        raise ValueError("pose requires [x,y,yawDeg]")
    return [_number(p[0], -1000, 1000), _number(p[1], -1000, 1000),
            _number(p[2], -360, 360)]


def _boxes(items, changes=False):
    if not isinstance(items, list) or len(items) > (5 if changes else 32):
        raise ValueError("invalid rectangle list")
    for item in items:
        if not isinstance(item, dict):
            raise ValueError("expected rectangle")
        box = dict(x=_number(item.get("x"), -1000, 1000),
                   y=_number(item.get("y"), -1000, 1000),
                   w=_number(item.get("w"), 0, 500),
                   h=_number(item.get("h"), 0, 500))
        if min(box["w"], box["h"]) <= 0:
            raise ValueError("rectangle must have positive area")
        if changes:
            box["at"] = _number(item.get("at"), 0, 1)
            if box["at"] >= 1:
                raise ValueError("at must be less than 1")
        yield box


def sanitize(config):
    """Validate basic types and ranges. Preserve event indices, drop metadata."""
    if not isinstance(config, dict):
        raise ValueError("expected a scenario")
    return dict(start=_pose(config.get("start")), goal=_pose(config.get("goal")),
                margin=_number(config.get("margin", 1.5), 0, 10),
                obstacles=list(_boxes(config.get("obstacles", []))),
                changes=list(_boxes(config.get("changes", []), changes=True)))


def _rect(name, box):
    return name, box["x"], box["y"], box["w"], box["h"]


def _radians(p):
    return p[0], p[1], radians(p[2])


def _train(pose):
    x, y, a = pose
    hitch = x - OFFSET * cos(a), y - OFFSET * sin(a), a
    return (*pose, *hitch, *hitch)


def _turn(angle):
    angle %= tau
    return 0.0 if tau - angle < 1e-9 else angle


def _connector(p, q):
    """Shortest feasible circle-straight-circle tangent, given tug end poses."""
    x, y, yaw = p
    u, v, end = q
    choices = []
    for a in (-1, 1):
        for b in (-1, 1):
            dx = u - x + RADIUS * (a * sin(yaw) - b * sin(end))
            dy = v - y + RADIUS * (b * cos(end) - a * cos(yaw))
            d, lateral = hypot(dx, dy), (b - a) * RADIUS
            if d < abs(lateral):
                continue
            bearing = atan2(dy, dx) - asin(lateral / d) if d > 1e-9 else yaw
            arcs = ((RADIUS * _turn(a * (bearing - yaw)), a),
                    (sqrt(max(0.0, d * d - lateral * lateral)), 0),
                    (RADIUS * _turn(b * (end - bearing)), b))
            choices.append((sum(ds for ds, _ in arcs), arcs))
    return min(choices)


def _roll(state, arcs):
    for length, sign in arcs:
        if length <= 1e-8:
            continue
        # Even a sub-step trip must have a moving sample between rest poses.
        n = max(2, ceil(length / STEP))
        angle = sign * length / (n * RADIUS)
        # move() advances along the chord at its midpoint heading.
        ds = 2 * RADIUS * sin(abs(angle) / 2) if sign else length / n
        delta = atan(BASE * angle / ds)
        for _ in range(n):
            state = move(state, ds, delta)
            yield state, ds


def _pivots(a, b, rect, margin):
    """Generate both bypass sides from the actual obstacle, in chord coordinates."""
    _, x, y, w, h = rect
    heading = atan2(b[1] - a[1], b[0] - a[0])
    c, s = cos(heading), sin(heading)
    span = (w * abs(s) + h * abs(c)) / 2
    # The wings trail the rear axle. Bias the bypass towards that offset.
    for advance, extra in ((14, 4), (14, 12), (0, 6), (28, 6)):
        for side in (-1, 1):
            offset = side * (span + HALF_SPAN + margin + extra)
            yield x + advance * c - offset * s, y + advance * s + offset * c, heading


@dataclass
class _Search:
    budget: int
    rejection: str = ""

    def consume(self, rectangles):
        self.budget -= max(1, rectangles)
        if self.budget < 0:
            raise TimeoutError


def _search(start, goal, boxes, margin, stats):
    """Best-first insertion of bypass poses at the first infeasible edge."""
    # Reject a blocked terminal tug even when the final aircraft angle is unknown.
    stats.rejection = ""
    gx, gy = goal[:2]
    for name, x, y, w, h in boxes:
        if abs(gx - x) <= w / 2 and abs(gy - y) <= h / 2:
            stats.rejection = f"目标点位于 {name} 内"
            return None
    first, _ = _connector(start[:3], goal)
    horizon = first + max(75, 0.25 * first)
    seen, queue = set(), []
    by_id = {box[0]: box for box in boxes}

    def offer(nodes):
        if nodes in seen:
            return
        seen.add(nodes)
        edges = [_connector(a, b) for a, b in zip(nodes, nodes[1:])]
        cost = sum(length for length, _ in edges)
        if cost <= horizon:
            heappush(queue, (cost, nodes, edges))

    offer((start[:3], goal))
    while queue:
        _, nodes, edges = heappop(queue)
        state = start
        path = []
        failed = False
        for i, (_, arcs) in enumerate(edges):
            for nxt, ds in _roll(state, arcs):
                stats.consume(len(boxes))
                if len(path) >= MAX_FRAMES:
                    raise TimeoutError
                gap, part, hit = sweep(state, nxt, boxes) if boxes else (None, "", "")
                if abs(degrees(nxt[2] - nxt[8])) >= 32:
                    stats.rejection = "车机夹角超限"
                    failed = True
                    break
                if gap is not None and (gap <= 0 or gap < margin):
                    failed = True
                    if not stats.rejection:
                        stats.rejection = f"直接路径 {part} 与 {hit} 扫掠间隙下界 {gap:.2f} m"
                    if len(nodes) < 5:
                        for via in _pivots(nodes[i], nodes[i + 1], by_id[hit], margin):
                            offer((*nodes[:i + 1], via, *nodes[i + 1:]))
                    break
                state = nxt
                path.append((state, ds, gap))
            if failed:
                break
        if not failed:
            if (hypot(state[0] - gx, state[1] - gy) < 1e-5
                    and abs(degrees((state[2] - goal[2] + pi) % tau - pi)) < 1e-5):
                return path
    return None


def _gap(state, boxes):
    return clearance(state, boxes)[0] if boxes else None


def simulate(config):
    """Return frames and events in SI units (angles in degrees), including failures."""
    frames, events = [], []
    result = dict(frames=frames, events=events, version=VERSION)
    t = 0.0
    plan = 1

    def event(kind, message, **extra):
        events.append(dict(t=t, kind=kind, message=message, **extra))

    def finish(outcome, message):
        event(outcome, message)
        return dict(result, outcome=outcome)

    try:
        cfg = sanitize(config)
    except ValueError as exc:
        return finish("invalid", str(exc))
    state, goal = _train(_radians(cfg["start"])), _radians(cfg["goal"])
    margin = cfg["margin"]
    boxes = [_rect(f"obstacles.{i}", b) for i, b in enumerate(cfg["obstacles"])]
    changes = sorted((b["at"], i, _rect(f"changes.{i}", b))
                     for i, b in enumerate(cfg["changes"]))

    def record(speed, gap):
        frames.append(dict(t=t, x=state[0], y=state[1], yaw=degrees(state[2]),
                           airYaw=degrees(state[8]), speed=speed, clearance=gap, plan=plan))

    def activate():
        _, index, box = changes.pop(0)
        boxes.append(box)
        event("change", "检测到新增障碍", index=index)
        current = _gap(state, boxes)
        old = frames[-1]["clearance"]
        frames[-1]["clearance"] = min(current, old) if old is not None else current
        return current > 0 and current >= margin

    event("start", "校验初始车组与静态障碍")
    record(0.0, _gap(state, boxes))
    if boxes and (frames[0]["clearance"] <= 0 or frames[0]["clearance"] < margin):
        return finish("invalid", "初始车组净空不足")
    # Obstructions present at t=0 must be checked even for a zero-length trip.
    while changes and changes[0][0] == 0:
        if not activate():
            return finish("unsafe", "障碍已侵入初始净空")
    stats = _Search(SEARCH_BUDGET)
    traveled = speed = 0.0
    initial = None
    while True:
        try:
            path = _search(state, goal, boxes, margin, stats)
        except TimeoutError:
            return finish("timeout", "搜索预算耗尽，保持停车")
        if path is None:
            reason = stats.rejection or "未找到满足终点约束的路线"
            return finish("blocked", f"{reason}，未找到可行路线，保持停车")
        remaining = sum(ds for _, ds, _ in path)
        if initial is None:
            initial = remaining
        else:
            if len(frames) >= MAX_FRAMES:
                return finish("timeout", "轨迹帧数达到上限")
            plan += 1
            t += 1.0
            record(0.0, _gap(state, boxes))
            event("replan", f"已从停车位置生成第 {plan} 条路径")
        braking = False
        for step, (nxt, ds, gap) in enumerate(path):
            if len(frames) >= MAX_FRAMES:
                return finish("timeout", "轨迹帧数达到上限")
            while changes and traveled + ds > changes[0][0] * initial:
                if not activate():
                    return finish("unsafe", "障碍已侵入当前净空，无法验证停车")
                braking = True
                braking = True
            if braking:
                if speed == 0:
                    break
                # End the braking path at the physical stop, not the next grid
                # point. Continue along the *old* curvature until stationary.
                stopping_distance = speed**2 / (2 * ACCEL)
                if ds > stopping_distance:
                    delta = atan(BASE * (nxt[2] - state[2]) / ds)
                    ds = stopping_distance
                    nxt = move(state, ds, delta)
                gap = sweep(state, nxt, boxes)[0]
                if gap <= 0 or gap < margin:
                    return finish("unsafe", "制动距离内净空不足，终止推演")
                next_speed = sqrt(max(0, speed**2 - 2 * ACCEL * ds))
                if next_speed < 1e-6:
                    next_speed = 0.0
            else:
                rest = max(0, remaining - ds) if step + 1 < len(path) else 0
                next_speed = min(SPEED, sqrt(speed**2 + 2 * ACCEL * ds),
                                 sqrt(2 * ACCEL * rest))
            t += 2 * ds / (speed + next_speed) if speed + next_speed else 2 * sqrt(ds / ACCEL)
            traveled += ds
            remaining -= ds
            speed = next_speed
            state = nxt
            record(speed, gap)
            if braking and not speed:
                break
        if not braking:
            if changes:
                return finish("invalid", "路径结束时仍有未触发的障碍")
            return finish("arrived", "已抵达目标位姿并停稳")
        if speed:
            return finish("unsafe", "制动轨迹不足，未验证停车")
        event("stop", "已停稳，重新评估路线")


def as_nav_paths(result, frame_id="map"):
    """ROS 2 nav_msgs/Path-shaped replay data, one message per executed plan.

    Never forwards a partially completed or failed route. Uses relative
    simulation time, not ROS clock time. No publisher, actuator or ROS imports.
    """
    if result["outcome"] != "arrived" or not result["frames"]:
        raise ValueError("only arrived runs are exportable")
    if not isinstance(frame_id, str) or not frame_id.strip():
        raise ValueError("expected frame id")
    paths = []
    current = None
    for f in result["frames"]:
        sec, ns = divmod(round(f["t"] * 1e9), 10**9)
        header = dict(stamp=dict(sec=sec, nanosec=ns), frame_id=frame_id)
        if current != f["plan"]:
            paths.append(dict(header=header, poses=[]))
            current = f["plan"]
        yaw = radians(f["yaw"])
        pose = dict(position=dict(x=f["x"], y=f["y"], z=0.0),
                    orientation=dict(x=0.0, y=0.0, z=sin(yaw / 2), w=cos(yaw / 2)))
        paths[-1]["poses"].append(dict(header=header, pose=pose))
    return paths

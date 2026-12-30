"""Deterministic scenario exploration and bounded counterexample reduction.

The runner takes a scenario and returns a checked run. It must be a bounded,
side-effect-free simulation: never connect a command transport or live robot.
"""

import argparse
from collections import Counter
from copy import deepcopy
import json
import math
from pathlib import Path
from random import Random
from time import monotonic

WEB_COUNT = 12
WEB_SHRINK = 8
WEB_SECONDS = 12
GENERATOR = "apron-variants-1"


def _bound(x, low, high):
    return round(max(low, min(high, x)), 3)


def _variant(base, rng, trial):
    """Cycle perturbation families so a short campaign covers different axes."""
    cfg = deepcopy(base)
    goal = cfg["goal"]
    changes = cfg.setdefault("changes", [])
    obstacles = cfg.setdefault("obstacles", [])
    mode = trial % 4
    if mode == 0:
        # Preserve the goal position, challenge the heading/clearance envelope.
        goal[2] = _bound(goal[2] + rng.uniform(-30, 30), -360, 360)
        cfg["margin"] = _bound(cfg.get("margin", 1.5) + rng.uniform(-0.5, 2), 0, 10)
        return "pose", cfg
    if mode == 1 and changes:
        change = rng.choice(changes)
        change["at"] = _bound(change["at"] + rng.uniform(-0.15, 0.35), 0, 0.999)
        changes.sort(key=lambda c: c["at"])
        return "timing", cfg
    if mode == 3 and (obstacles or changes):
        obj = rng.choice(obstacles + changes)
        axis = rng.choice(["x", "y"])
        obj[axis] = _bound(obj[axis] + rng.uniform(-12, 12), -1000, 1000)
        return "placement", cfg

    # Probe a cross traffic obstruction along the start-goal chord. Its location
    # is independent of the planner and does not presume a particular route.
    sx, sy, _ = cfg["start"]
    dx, dy = goal[0] - sx, goal[1] - sy
    norm = max(math.hypot(dx, dy), 1e-6)
    u = rng.uniform(0.46, 0.83)
    offset = rng.uniform(-22, 22)
    obj = dict(
        x=_bound(sx + dx * u - dy * offset / norm, -1000, 1000),
        y=_bound(sy + dy * u + dx * offset / norm, -1000, 1000),
        w=round(rng.uniform(2, 12), 3),
        h=round(rng.uniform(3, 25), 3),
    )
    if mode != 2 and len(changes) < 5:
        changes.append(dict(obj, at=round(rng.uniform(0.08, u - 0.08), 3)))
        changes.sort(key=lambda c: c["at"])
        return "appearance", cfg
    if len(obstacles) < 32:
        obstacles.append(obj)
        return "static", cfg
    obstacles[rng.randrange(len(obstacles))] = obj
    return "replacement", cfg


def _signature(run):
    """Keep the same failed criteria, not merely any unsuccessful outcome."""
    if run["passed"]:
        return None
    names = sorted(c["name"] for c in run.get("checks", []) if not c["passed"])
    return run["outcome"] + " | " + ", ".join(names) if names else run["outcome"]


def _simplifications(case, base):
    # Remove large groups first; on acceptance restart from the smaller case.
    for field in ("changes", "obstacles"):
        items = case.get(field, [])
        size = len(items)
        while size:
            for i in range(0, len(items), size):
                yield dict(case, **{field: items[:i] + items[i + size:]})
            size //= 2
    for key in ("goal", "margin"):
        if key in case and key in base and case[key] != base[key]:
            yield dict(case, **{key: base[key]})


def _integer(value, field, low, high):
    if type(value) is not int or not low <= value <= high:
        raise ValueError(f"{field} 必须是 {low} 到 {high} 之间的整数")
    return value


def explore(config, expected, seed, count, runner):
    """HTTP entry point. Stop scheduling at 12 seconds or 12 + 8 calls."""
    _integer(count, "count", 1, WEB_COUNT)
    return _search(config, expected, seed, count, runner, WEB_SHRINK, WEB_SECONDS)


def _search(config, expected, seed, count, runner, budget, seconds):
    from workbench.core import scenario

    config = scenario(config)
    _integer(seed, "seed", 0, 2**32 - 1)
    _integer(count, "count", 1, 1000)
    if expected not in ("arrived", "blocked"):
        raise ValueError("expected 必须为 arrived 或 blocked")
    deadline = monotonic() + seconds
    rng = Random(seed)
    outcomes = Counter()
    trials = []
    first = index = signature = version = None
    failures = 0
    for i in range(count):
        if monotonic() >= deadline:
            break
        kind, case = _variant(config, rng, i)
        run = runner(deepcopy(case))
        version = run.get("version")
        outcomes[run["outcome"]] += 1
        sig = _signature(run)
        trials.append(dict(index=i + 1, kind=kind, outcome=run["outcome"], passed=run["passed"]))
        if sig is not None:
            failures += 1
            if first is None:
                first, index, signature = case, i + 1, sig

    minimized = first
    attempts = 0
    exhausted = len(trials) != count
    if first is not None:
        while True:
            for smaller in _simplifications(minimized, config):
                if attempts >= budget or monotonic() >= deadline:
                    exhausted = True
                    break
                attempts += 1
                if _signature(runner(deepcopy(smaller))) == signature:
                    minimized = smaller
                    break
            else:
                break
            if exhausted:
                break

    summary = f"完成 {len(trials)}/{count} 组扰动，{failures} 组未满足原验收条件。"
    if first is not None:
        summary += f"首例为第 {index} 组，尝试简化 {attempts} 次。请确认改变后的场景是否仍应满足原预期。"
    if exhausted:
        summary += "已达到时间或简化次数上限。"
    return dict(
        generator=GENERATOR, version=version, base=deepcopy(config), expected=expected,
        seed=seed, requested=count, trials=len(trials), failures=failures,
        outcomes=dict(outcomes), samples=trials, first=first, first_index=index,
        signature=signature, minimized=minimized, shrink_trials=attempts,
        complete=len(trials) == count, exhausted=exhausted, summary=summary,
    )


def bracket(config, expected, low, high, runner):
    """Probe changes[0].at. Preserve opposite verdicts without assuming monotonicity."""
    from workbench.core import scenario

    config = scenario(config)
    if expected not in ("arrived", "blocked") or not config["changes"]:
        raise ValueError("请提供有效预期和至少一个动态障碍")
    if (not all(type(v) in (float, int) for v in (low, high)) or
            not 0 <= low < high < 1):
        raise ValueError("变化区间必须满足 0 ≤ 下界 < 上界 < 1")
    samples = []

    def probe(at):
        case = deepcopy(config)
        case["changes"][0]["at"] = at
        run = runner(deepcopy(case))
        sample = dict(index=len(samples) + 1, at=at, outcome=run["outcome"],
                      passed=run["passed"], signature=_signature(run))
        samples.append(sample)
        return sample, case

    left, right = probe(low), probe(high)
    if left[0]["passed"] == right[0]["passed"]:
        raise ValueError("两端判定相同，无法夹逼。区间内部仍可能存在其他结果，请更换端点")
    for _ in range(8):
        a, b = left[0]["at"], right[0]["at"]
        mid = (a + b) / 2
        if not a < mid < b:
            break
        sample = probe(mid)
        if sample[0]["passed"] == left[0]["passed"]:
            left = sample
        else:
            right = sample
    ok, failed = (left, right) if left[0]["passed"] else (right, left)
    summary = (f"首个动态障碍的出现比例取 {ok[0]['at']:.8g} 时通过，"
               f"取 {failed[0]['at']:.8g} 时未通过。"
               "这是局部相邻样本，不代表全局阈值。")
    return dict(
        generator="change-bracket-1", expected=expected, base=config,
        samples=samples, lower=left[0], upper=right[0], passing=ok[1],
        counterexample=failed[1], signature=failed[0]["signature"], summary=summary,
    )


def replay(result, runner):
    """Use the exact saved configuration; do not regenerate after a code change."""
    if not isinstance(result, dict):
        raise ValueError("复测需要搜索结果对象")
    bracketed = result.get("generator") == "change-bracket-1"
    case = result.get("counterexample" if bracketed else "minimized")
    if not isinstance(case, dict) or not result.get("signature"):
        raise ValueError("该批次没有可复现的反例")
    run = runner(deepcopy(case))
    return dict(run, replay={
        "seed": result.get("seed"), "index": result.get("first_index"),
        "originalVersion": result.get("version"),
        "sameFailure": _signature(run) == result["signature"],
    })


def main():
    from simulation.airport.algorithms.freeplan import PRESETS
    from workbench.core import VERSION, run_case, strict_json

    parser = argparse.ArgumentParser(description="仿真参数探索与反例复测")
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--preset", choices=list(PRESETS), default="nominal")
    source.add_argument("--config", type=Path, help="仅包含场景配置的 JSON 文件")
    source.add_argument("--replay", type=Path, help="重跑搜索结果中保存的简化场景")
    parser.add_argument("--expected", choices=["arrived", "blocked"])
    parser.add_argument("--bracket", type=float, nargs=2, metavar=("LOW", "HIGH"),
                        help="固定其他参数，缩小首个动态障碍出现时的通过与未通过区间")
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--count", type=int, default=6)
    parser.add_argument("--seconds", type=int, default=60)
    parser.add_argument("--output", type=Path, help="新建 JSON 文件，拒绝覆盖已有记录")
    args = parser.parse_args()
    try:
        if args.replay:
            if args.bracket:
                raise ValueError("复测与区间探索不能同时进行")
            report = strict_json(args.replay.read_text(encoding="utf-8"))
            if args.expected is not None and args.expected != report["expected"]:
                raise ValueError("复测不能变更原预期")
            result = replay(report, lambda c: run_case(c, report["expected"], "反例复测"))
        else:
            config = (strict_json(args.config.read_text(encoding="utf-8"))
                      if args.config else PRESETS[args.preset])
            expected = args.expected or ("blocked" if args.preset == "blocked" else "arrived")
            seconds = _integer(args.seconds, "seconds", 1, 3600)
            def runner(case):
                return run_case(case, expected, "场景探索")

            if args.bracket:
                result = bracket(config, expected, *args.bracket, runner)
                result["version"] = VERSION
            else:
                result = _search(config, expected, args.seed, args.count, runner, 24, seconds)
        payload = json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False)
        if args.output:
            args.output.parent.mkdir(exist_ok=True, parents=True)
            with args.output.open("x", encoding="utf-8") as file:
                file.write(payload + "\n")
            print(result.get("summary") or result["replay"])
            print(args.output)
        else:
            print(payload)
    except (ValueError, OSError, KeyError, TypeError, IndexError, AttributeError, OverflowError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()

"""Offline evidence diagnosis and optional, advisory local model suggestions."""

import argparse
from collections import Counter
from copy import deepcopy
from http.client import HTTPConnection, HTTPException
import json
import math
from pathlib import Path
import re

_OUTCOMES = {
    "arrived": "到位", "blocked": "受阻停车", "invalid": "输入无效",
    "unsafe": "触发安全约束", "timeout": "搜索超时",
}
_EVENTS = {"start", "change", "stop", "replan", "arrived", "blocked", "unsafe", "invalid", "timeout"}


# The model ranks hypotheses and probes. The program owns the displayed
# wording and all metrics, so invented numbers cannot enter a verdict.
_HYPOTHESES = {
    "clearance": "障碍尺寸或位置可能限制机翼与机尾的扫掠空间。",
    "timing": "动态障碍出现时机可能影响停车与改道空间。",
    "heading": "终点航向约束可能改变可行路径。",
    "telemetry": "记录完整性或采样间隔值得复核。",
    "uncertain": "证据不足，暂不能归因。",
}
_REVIEW = {
    "sweep": "对照全车组扫掠净距和车辆当前位置的净距。",
    "braking": "逐帧核对障碍出现、制动、停车和路径切换的顺序。",
    "target": "核对目标位姿、实际位姿和最终停车状态。",
    "sampling": "核对相邻帧的时间差、速度和位移。",
}


def _finite(value):
    return type(value) in (float, int) and math.isfinite(value)


def diagnose(run):
    """Rules only. Explain the evidence without inferring a physical root cause."""
    if not isinstance(run, dict):
        raise ValueError("需要单次运行记录")
    expected, outcome = run.get("expected"), run.get("outcome")
    passed = run.get("passed") is True
    verdict = "通过" if passed else "未通过"
    result = (f"预期{_OUTCOMES.get(expected, '未知')}，记录终态为{_OUTCOMES.get(outcome, '未知')}，"
              f"验收{verdict}。")
    events = run.get("events", [])
    if any(e.get("kind") == "change" for e in events):
        count = sum(e.get("kind") == "replan" for e in events)
        result += f"障碍发生变化，本轮记录 {count} 次计划切换。"
    frames = run.get("frames", [])
    measured = [r for r in frames if _finite(r.get("clearance")) and _finite(r.get("t"))]
    if measured:
        near = min(measured, key=lambda r: r["clearance"])
        result += f"最小记录净距 {near['clearance']:.2f} m，出现在 {near['t']:.2f} s。"
    if outcome == "blocked" and passed:
        return result + "该场景要求受阻停车，需与到位任务分开统计。"
    if passed:
        return result
    failed = {c.get("name") for c in run.get("checks", []) if c.get("passed") is False}
    if "采样连续" in failed and len(frames) >= 2:
        earlier, later = max(zip(frames, frames[1:]), key=lambda f: f[1]["t"] - f[0]["t"])
        result += (f"采样异常，最大间隔 {later['t'] - earlier['t']:.2f} s"
                   f"（{earlier['t']:.2f} 至 {later['t']:.2f} s）。请核对时钟与丢帧记录。")
    if "全车组扫掠" in failed:
        result += "扫掠净距未达要求，请检查最小净距前后的机翼和机尾轨迹。"
    if "障碍注入" in failed:
        result += "计划障碍没有全部出现，请确认场景是否提前终止。"
    if expected == outcome:
        return result + "终态符合预期，但其他验收条件未满足。请核对失败断言及证据完整性。"
    return result + {
        "invalid": "先检查起终点位姿、障碍尺寸及重叠，再判断路径是否可达。",
        "blocked": "对比原场景与简化场景的通道宽度和机翼扫掠空间。受阻停车不一定是算法缺陷。",
        "timeout": "记录搜索预算和场景规模，固定输入复测。超时不能证明无路可走。",
        "unsafe": "优先排查首次越界前后的速度、转角及扫掠净距，隔离该用例。",
        "arrived": "检查原本应阻断通道的障碍是否仍然生效，以及是否存在合法绕行路线。",
    }.get(outcome, "终态未知，先检查记录格式与时间戳。")


def _summary(run):
    """Allow only enumerations and numeric aggregates. Omit all user-supplied free text."""
    metrics = run.get("metrics", {})
    checks = run.get("checks", [])
    config = run["config"]
    return {
        "outcome": run["outcome"] if run["outcome"] in _OUTCOMES else "unknown",
        "expected": run["expected"] if run["expected"] in _OUTCOMES else "unknown",
        "passed": run["passed"] is True,
        "failed_checks": sum(c.get("passed") is False for c in checks),
        "metrics": {k: round(metrics[k], 3) for k in
                    ("duration", "minClearance", "distance", "replans") if _finite(metrics.get(k))},
        "event_counts": dict(Counter(e["kind"] for e in run.get("events", [])
                                     if e.get("kind") in _EVENTS)),
        "n_static": len(config.get("obstacles", [])),
        "n_dynamic": len(config.get("changes", [])),
        "margin": config["margin"] if _finite(config.get("margin")) else None,
    }


def _candidate(config, choice):
    """Map a model-selected enumeration to a small, inspectable scenario delta."""
    from workbench.core import scenario

    case = deepcopy(config)
    if choice in ("earlier", "later") and case.get("changes"):
        first = case["changes"][0]
        delta = -0.05 if choice == "earlier" else 0.05
        first["at"] = round(min(0.999, max(0, first["at"] + delta)), 3)
        case["changes"].sort(key=lambda c: c["at"])
    elif choice == "margin_up":
        case["margin"] = round(min(10, case.get("margin", 1.5) + 0.5), 3)
    elif choice == "heading":
        yaw = case["goal"][2]
        case["goal"][2] = yaw + (5 if yaw <= 355 else -5)
    else:
        raise ValueError("建议的变化不适用于此配置")
    if case == config:
        raise ValueError("建议未改变输入")
    return scenario(case)


def suggest(run, model):
    """Call only a local chat endpoint. Never execute a suggestion or modify a run."""
    from workbench.core import scenario, strict_json

    if not isinstance(run, dict) or run.get("source") != "simulation":
        raise ValueError("模型建议只接受仿真记录")
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_./:-]{0,127}", model):
        raise ValueError("模型名称无效")
    config = scenario(run.get("config"))
    summary = _summary(run)
    choices = ["heading"]
    if config.get("margin", 1.5) < 10:
        choices.append("margin_up")
    if config.get("changes"):
        at = config["changes"][0]["at"]
        if at > 0:
            choices.append("earlier")
        if at < 0.999:
            choices.append("later")
    prompt = (
        "分析无杆飞机牵引车离线仿真结果。区分推测和已知，不下真机安全结论。"
        "仅输出 JSON 对象，恰有三个字段。各选一个最相关的枚举名。"
        "hypothesis（假设）可选 " + ", ".join(_HYPOTHESES) +
        "，check（复核步骤）可选 " + ", ".join(_REVIEW) +
        "，probe（下一条扰动）：heading 表示终点朝向变化 5 度，margin_up 表示"
        "净距要求增加 0.5 米，earlier 或 later 表示障碍出现提前或延后 5% 路程。"
        "probe 只能使用 " + ", ".join(choices)
    )
    body = json.dumps({
        "model": model, "stream": False, "format": "json",
        "options": {"temperature": 0, "num_predict": 512},
        "messages": [{"role": "system", "content": prompt},
                     {"role": "user", "content": json.dumps(summary, allow_nan=False)}],
    }).encode("utf-8")
    conn = HTTPConnection("127.0.0.1", 11434, timeout=45)
    try:
        conn.request("POST", "/api/chat", body=body, headers={"Content-Type": "application/json"})
        response = conn.getresponse()
        if response.status != 200:
            raise ValueError(f"本机模型接口返回 HTTP {response.status}")
        raw = response.read(65537)
        if len(raw) > 65536:
            raise ValueError("模型响应过长")
        envelope = strict_json(raw)
        message = envelope.get("message") if isinstance(envelope, dict) else None
        if not isinstance(message, dict) or not isinstance(message.get("content"), str):
            raise ValueError("模型响应格式错误")
        answer = strict_json(message["content"])
    finally:
        conn.close()
    if not isinstance(answer, dict) or set(answer) != {"probe", "hypothesis", "check"}:
        raise ValueError("模型返回字段不符合约定")
    if (not all(isinstance(s, str) for s in answer.values())
            or answer["probe"] not in choices or answer["check"] not in _REVIEW
            or answer["hypothesis"] not in _HYPOTHESES):
        raise ValueError("模型输出格式无效")
    return {
        "reviewRequired": True,
        "hypothesis": _HYPOTHESES[answer["hypothesis"]], "check": _REVIEW[answer["check"]],
        "probe": answer["probe"], "candidate": _candidate(config, answer["probe"]),
    }


def main():
    from workbench.core import strict_json

    parser = argparse.ArgumentParser(description="分析单次仿真记录，默认只运行本地规则")
    parser.add_argument("--run", required=True, type=Path)
    parser.add_argument("--model", help="显式调用本机 127.0.0.1:11434 的兼容模型")
    args = parser.parse_args()
    try:
        run = strict_json(args.run.read_text(encoding="utf-8"))
        if not isinstance(run, dict) or not {"config", "expected", "outcome", "passed"} <= run.keys():
            raise ValueError("需要单次运行记录，请先复测批次反例")
        print("规则诊断  " + diagnose(run))
        if args.model:
            suggestion = suggest(run, args.model)
            print("模型建议待人工复核，未执行")
            print(json.dumps(suggestion, ensure_ascii=False, indent=2, allow_nan=False))
    except (ValueError, OSError, KeyError, TypeError, HTTPException, IndexError, AttributeError, OverflowError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()

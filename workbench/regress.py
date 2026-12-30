"""Single CI entry for reviewed scenarios, with optional local message regression."""
import argparse
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import subprocess
import sys
from xml.etree import ElementTree as ET

from .core import ROOT, VERSION, require, run_case, strict_json, suite
from .server import encode, report, state


def reviewed(manifest):
    if manifest is None:
        runs = suite()
        # A broken recording MUST be rejected. The run stays red in the report.
        return [(r, [] if i < 3 else ["采样连续"]) for i, r in enumerate(runs)]
    entries = strict_json(manifest.read_bytes())
    require(isinstance(entries, list) and 1 <= len(entries) <= 64, "清单需要 1–64 个场景")
    result = []
    for entry in entries:
        require(isinstance(entry, dict) and set(entry) == {"config", "name", "expected"},
                "每项需有 config、name、expected")
        result.append((run_case(**entry), []))
    return result


def messages(out):
    """Run the existing four local workers. Never accept transport mode from a manifest."""
    env = dict(os.environ, RESULTS_DIR=str((out/"messages").resolve()))
    case = "scenarios/lifecycle.json"
    path = subprocess.check_output(["node", "run.mjs", "demo", case], text=True,
                                   cwd=ROOT, env=env, timeout=60).strip()
    return subprocess.check_output(["node", "verify-report.mjs", path, "demo", case],
                                   text=True, cwd=ROOT, env=env, timeout=60).strip()


def run(out, manifest=None, with_messages=False):
    out.mkdir(parents=True, exist_ok=False)
    batch = reviewed(manifest)
    tests = ET.Element("testsuite", name="towlab")
    summary = {"version": VERSION, "sourceRevision": os.environ.get("SOURCE_REVISION"),
               "cases": [], "messages": None}
    for i, (record, required) in enumerate(batch):
        failed = [c["name"] for c in record["checks"] if not c["passed"]]
        ok = failed == required
        title = record["name"] + ("（应检出断言失败）" if required else "")
        item = ET.SubElement(tests, "testcase", name=title, classname="tow")
        if not ok:
            ET.SubElement(item, "failure", message=record["outcome"]).text = record["diagnosis"]
        filename = f"case-{i+1:02d}.json"
        (out/filename).write_text(encode(record), encoding="utf-8")
        summary["cases"].append(dict(file=filename, name=title, verified=ok,
                                     failed=failed, expectedFailures=required))
    if with_messages:
        item = ET.SubElement(tests, "testcase", name="Lifecycle", classname="messages")
        try:
            summary["messages"] = messages(out)
        except (OSError, subprocess.SubprocessError) as exc:
            ET.SubElement(item, "failure", message="Message verification failed").text = str(exc)
    failures = len(tests.findall("testcase/failure"))
    summary["verified"] = failures == 0
    tests.set("tests", str(len(tests)))
    tests.set("failures", str(failures))
    ET.ElementTree(tests).write(out/"junit.xml", encoding="utf-8", xml_declaration=True)
    (out/"summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    (out/"index.html").write_text(report(state([r for r, _ in batch])), encoding="utf-8")
    return summary["verified"]


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="执行已审核场景并生成 JUnit 和离线报告")
    parser.add_argument("--manifest", type=Path)
    parser.add_argument("--messages", action="store_true", help="同时验证 Node.js 本地任务生命周期")
    folder = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
    parser.add_argument("--out", type=Path, default=Path("results")/("towlab-"+folder))
    args = parser.parse_args()
    try:
        ok = run(args.out, args.manifest, args.messages)
        print(args.out)
        sys.exit(0 if ok else 1)
    except (OSError, ValueError) as exc:
        print(exc, file=sys.stderr)
        sys.exit(2)

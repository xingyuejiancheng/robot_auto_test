"""Run with python -m workbench from the repository root."""
import argparse
import json
from pathlib import Path
import shutil
import sys
import webbrowser


def main():
    if sys.version_info < (3, 10):
        sys.exit("Python 3.10+ required")
    from .core import VERSION, run_case, strict_json, suite
    from .server import Archive, HISTORY, Server, report, state

    parser = argparse.ArgumentParser(description="TowLab · 本地机器人回归测试")
    parser.add_argument("--history", type=Path, default=HISTORY, help="独立的本地历史数据库")
    parser.add_argument("--port", type=int, default=8765, help="127.0.0.1 端口，0 表示自动选择")
    parser.add_argument("--no-browser", action="store_true")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--check", action="store_true", help="验证预设与预期失败样本")
    mode.add_argument("--export", type=Path, help="生成只包含四个标准案例的离线报告")
    mode.add_argument("--run", type=Path, help="读取场景 JSON 并输出完整记录")
    parser.add_argument("--expected", choices=("arrived", "blocked"), default="arrived")
    args = parser.parse_args()
    if args.check or args.export:
        runs = suite()
        print(f"TowLab {VERSION}  Python {sys.version.split()[0]}")
        for command in ("node", "docker", "ros2"):
            print(f"{command} (optional): {shutil.which(command) or 'not found'}")
        for r in runs:
            print(r["name"], r["outcome"], "PASS" if r["passed"] else "FAIL", len(r["frames"]))
        detected = {check["name"] for check in runs[-1]["checks"] if not check["passed"]}
        if (not all(r["passed"] for r in runs[:3]) or detected != {"采样连续"}
                or not runs[0]["metrics"]["replans"]):
            sys.exit("预设回归结果不符合预期")
        print("OK: 3 positive assertions + 1 detected evidence gap")
        if args.export:
            args.export.parent.mkdir(exist_ok=True, parents=True)
            with args.export.open("x", encoding="utf-8") as out:
                out.write(report(state(runs)))
            print(args.export)
        return
    if args.run:
        config = strict_json(args.run.read_bytes())
        r = run_case(config, args.expected)
        print(json.dumps(r, ensure_ascii=False, allow_nan=False))
        sys.exit(0 if r["passed"] else 1)
    if not 0 <= args.port <= 65535:
        parser.error("端口范围 0–65535")
    with Server(Archive(args.history), args.port) as server:
        print(f"TowLab {VERSION}  {server.url}   Ctrl+C 退出", flush=True)
        if not args.no_browser:
            webbrowser.open(server.url)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError) as error:
        sys.exit(str(error))

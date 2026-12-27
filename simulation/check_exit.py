"""Require a clean exit for every process started by ros2 launch."""
import re
import sys
from pathlib import Path


def check_exit(log):
    started = set(re.findall(r'process started with pid \[(\d+)\]', log))
    clean = set(re.findall(r'process has finished cleanly \[pid (\d+)\]', log))
    if not started or started != clean or re.search(r'process has died|Segmentation fault|SIGSEGV', log):
        raise ValueError(f"Incomplete shutdown. Missing clean exits for PIDs {sorted(started-clean)}")
    return len(clean)


if __name__ == "__main__":
    directory = Path(sys.argv[1])
    count = check_exit((directory / "gazebo.log").read_text())
    diagnostic = (directory / "shutdown.log").read_text()
    if "Traceback" in diagnostic or "Lifecycle shutdown failed" in diagnostic:
        raise RuntimeError(diagnostic)
    if diagnostic:
        print("Lifecycle service warning. Process group stopped via SIGINT. See shutdown.log.", file=sys.stderr)
    print(f"Verified {count} clean process exits.")

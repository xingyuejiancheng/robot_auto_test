"""Create a portable, offline top-down view of the measured poses and joints."""
import json
from pathlib import Path
import sys


def render(folder):
    data = json.loads((folder / "drive.json").read_text())
    payload = json.dumps(data, allow_nan=False, separators=(",", ":")).replace("<", "\\u003c")
    template = Path(__file__).with_name("replay.html").read_text()
    (folder / "index.html").write_text(template.replace("/*TELEMETRY*/null", payload))


if __name__ == "__main__":
    render(Path(sys.argv[1]))

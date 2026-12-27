"""Stage the exact companion revision, or check an already staged offline bundle."""

import hashlib
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
LOCK = json.loads((HERE / "inputs.json").read_text())
CACHE = HERE / "inputs"


def prepare(checkout=None):
    for path, expected in LOCK["files"].items():
        rel = Path(path)
        dest = CACHE / ("tug_perception" if rel.suffix == ".py" else "") / rel.name
        source = checkout / rel if checkout else dest
        if not source.is_file():
            raise FileNotFoundError(
                f"{source}: prepare the paired project first (docs/airport.md)"
            )
        data = source.read_bytes()
        # The companion repository uses SHA-256 Git object IDs.
        digest = hashlib.sha256(f"blob {len(data)}\0".encode() + data).hexdigest()
        if digest != expected:
            raise ValueError(f"Unverified companion input: {source}")
        if checkout:
            dest.parent.mkdir(exist_ok=True, parents=True)
            dest.write_bytes(data)
    return CACHE


if __name__ == "__main__":
    prepare(Path(sys.argv[1]) if len(sys.argv) > 1 else None)
    print("Verified aircraft_angle_detection", LOCK["revision"])

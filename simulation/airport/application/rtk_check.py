"""Read-only validation of paired, timestamped NMEA recordings or live JSON lines."""

import argparse
import json
import sys
from select import select
from time import monotonic
import os
from ..adapters.rtk import paired
from ..algorithms.rtk import Receiver, Survey


def receive(fd):
    """Read from an already configured serial port or pipe. Stop on silence."""
    buffer = b""
    deadline = monotonic() + 2
    while True:
        if (
            monotonic() >= deadline
            or not select([fd], [], [], max(0, deadline - monotonic()))[0]
        ):
            raise ValueError("TIMEOUT")
        data = os.read(fd, 4096)
        stamp = monotonic()
        if not data:
            if buffer:
                raise ValueError("TRUNCATED")
            return
        buffer += data
        while b"\n" in buffer:
            raw, buffer = buffer.split(b"\n", 1)
            line = raw.decode("ascii")
            if line[3:6] in ("GGA", "HDT"):
                deadline = stamp + 0.30
            yield stamp, line
        if len(buffer) > 4096:
            raise ValueError("NMEA")


def audit(lines, survey):
    receiver = Receiver(survey)
    seen = False
    for i, line in enumerate(lines, 1):
        seen = True
        try:
            sample = json.loads(line)
            pose = receiver.fix(**sample)
        except (TypeError, ValueError, OverflowError) as exc:
            raise ValueError(f"record {i}: {exc}") from exc
        yield dict(stamp=sample["stamp"], east=pose[0], north=pose[1], yaw_rad=pose[2])
    if not seen:
        raise ValueError("empty input")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "recording", type=argparse.FileType("r"), help="paired JSONL, or - for stdin"
    )
    parser.add_argument(
        "--live",
        action="store_true",
        help="read live interleaved NMEA instead of JSONL",
    )
    parser.add_argument(
        "--origin", type=float, nargs=2, required=True, metavar=("LAT", "LON")
    )
    parser.add_argument(
        "--arm", type=float, nargs=2, required=True, metavar=("FORWARD", "LEFT")
    )
    parser.add_argument("--heading-bias", type=float, default=0.0)
    args = parser.parse_args()
    try:
        survey = Survey(*args.origin, *args.arm, args.heading_bias)
        records = args.recording
        if args.live:
            records = (json.dumps(s) for s in paired(receive(args.recording.fileno())))
        for item in audit(records, survey):
            print(json.dumps(item, allow_nan=False), flush=True)
    except ValueError as exc:
        print(f"RTK rejected: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())

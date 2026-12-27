"""Compare sensor timing and measured ranges between commissioning runs."""

import argparse
from collections import defaultdict
import json
from math import ceil
from pathlib import Path
from statistics import median


def summarize(rows):
    series = defaultdict(list)
    first = None
    last = None
    for row in rows:
        if row.get("trip") and first is None:
            first = {k: row.get(k) for k in ("stamp", "trip", "reason")}
        if "pose" not in row:
            continue
        for key in (
            "angle_deg",
            "speed_mps",
            "peak_kn",
            "wheel_deg",
            "braking_estimate_m",
        ):
            if key in row:
                series[key].append(row[key])
        for key, age in row["age_s"].items():
            series[key + "_age_ms"].append(age * 1000)
        series["abs_pair_skew_ms"].append(abs(row["skew_s"]) * 1000)
        if last is not None:
            series["interval_ms"].append((row["stamp"] - last) * 1000)
        last = row["stamp"]
    metrics = {}
    for name, values in series.items():
        values.sort()
        metrics[name] = dict(
            n=len(values),
            min=values[0],
            median=median(values),
            p99=values[ceil(0.99 * len(values)) - 1],
            max=values[-1],
        )
    return dict(pairs=len(series["angle_deg"]), first_trip=first, metrics=metrics)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("records", type=Path, nargs="+")
    args = parser.parse_args()
    for path in args.records:
        with path.open() as stream:
            result = summarize(json.loads(line) for line in stream)
            print(json.dumps(dict(file=str(path), **result), indent=2, allow_nan=False))

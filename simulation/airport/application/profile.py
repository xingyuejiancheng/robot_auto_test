"""Validate an entire installation before starting drivers or creating subscribers."""

import json
import math
from pathlib import Path

from ..algorithms.rtk import Survey
from ..algorithms.safety import Guard

CONFIG = Path(__file__).resolve().parents[1] / "config"
SIM = CONFIG / "sim.json"


# The schema is independent of editable deployment files. Missing calibration
# must never inherit the default values of the simulation Survey.
def _numbers(names):
    return dict.fromkeys(names.split(), float)


COMMON = dict(
    platform=str,
    survey=_numbers("lat lon forward left heading_bias"),
    timing=_numbers("image_age state_age pair_skew pose_skew"),
    limits=dict(
        _numbers("speed warning_speed braking latency"), angles_deg=list, loads_kn=list
    ),
)
SCHEMAS = {
    "sim": dict(
        COMMON, control=_numbers("tonnes steering_rate acceleration temperature")
    ),
    "real": dict(
        COMMON,
        calibration=dict(
            _numbers(
                "joint_zero_rad joint_sign speed_scale load_zero_x_n load_zero_y_n"
            ),
            joint_name=str,
            laser=_numbers("x y yaw min_range max_range"),
            camera=_numbers("x y yaw height width_px height_px fx fy cx cy"),
        ),
        topics=dict.fromkeys(
            "rtk laser camera joint speed load wheel_estimate".split(), str
        ),
        frames=dict.fromkeys("laser camera speed load".split(), str),
    ),
}


def _check(data, schema, key="profile"):
    if isinstance(schema, dict):
        if not isinstance(data, dict) or set(data) != set(schema):
            raise ValueError(f"{key}: expected fields {sorted(schema)}")
        for field, value in schema.items():
            _check(data[field], value, key + "." + field)
    elif schema is list:
        if not isinstance(data, list) or len(data) != 2:
            raise ValueError(key)
        for item in data:
            _check(item, float, key)
    elif schema is str:
        if not isinstance(data, str) or (
            not data.strip() and key != "profile.topics.wheel_estimate"
        ):
            raise ValueError(key)
    elif type(data) not in (int, float) or not math.isfinite(data):
        raise ValueError(f"{key}: finite number required")


def validate(data, platform):
    if (
        not isinstance(data, dict)
        or platform not in ("sim", "real")
        or data.get("platform") != platform
    ):
        raise ValueError(f"expected {platform} profile")
    _check(data, SCHEMAS[platform])
    Survey(**data["survey"])
    timing = data["timing"]
    if (
        min(timing.values()) <= 0
        or max(timing.values()) > 0.30
        or timing["pair_skew"] > timing["image_age"]
    ):
        raise ValueError("timing")
    limits = data["limits"]
    if not (
        0 < limits["angles_deg"][0] < limits["angles_deg"][1] <= 90
        and 0 < limits["loads_kn"][0] < limits["loads_kn"][1]
        and 0 < limits["warning_speed"] <= limits["speed"]
        and limits["braking"] > 0
        and limits["latency"] >= 0
    ):
        raise ValueError("limits")
    if platform == "sim":
        if min(data["control"].values()) <= 0:
            raise ValueError("control")
        return data
    cal = data["calibration"]
    laser, cam = cal["laser"], cal["camera"]
    if not 0 <= laser["min_range"] < laser["max_range"]:
        raise ValueError("laser range")
    if not (
        min(cam["fx"], cam["fy"], cam["height"]) > 0
        and all(type(cam[k]) is int for k in ("width_px", "height_px"))
        and 0 <= cam["cx"] < cam["width_px"]
        and 0 <= cam["cy"] < cam["height_px"]
    ):
        raise ValueError("camera calibration")
    if cal["joint_sign"] not in (-1, 1) or cal["speed_scale"] <= 0:
        raise ValueError("encoder calibration")
    topics = [v for v in data["topics"].values() if v]
    if len(set(topics)) != len(topics) or any(not v.startswith("/") for v in topics):
        raise ValueError("topics")
    return data


def load(path, platform):
    return validate(json.loads(Path(path).read_text()), platform)


def make_guard(profile):
    v = profile["limits"]
    return Guard(
        v["angles_deg"],
        v["loads_kn"],
        speed=v["speed"],
        warning_speed=v["warning_speed"],
        braking=v["braking"],
        latency=v["latency"],
    )

"""Dual antenna GGA + HDT receiver. WGS84 local tangent approximation (< 300 m)."""

from dataclasses import dataclass
from math import sin, cos, atan2, radians, sqrt, hypot, isfinite
from functools import reduce
from operator import xor


@dataclass(frozen=True)
class Survey:
    lat: float = 31.0
    lon: float = 118.0
    forward: float = 2.8
    left: float = 0.15
    heading_bias: float = 0.0

    def __post_init__(self):
        if (
            not all(
                map(
                    isfinite,
                    (self.lat, self.lon, self.forward, self.left, self.heading_bias),
                )
            )
            or not -89 < self.lat < 89
            or abs(self.lon) > 180
        ):
            raise ValueError("SURVEY")

    def scales(self):
        e2 = 0.00669437999014
        lat = radians(self.lat)
        den = sqrt(1 - e2 * sin(lat) ** 2)
        return 6378137 * cos(lat) / den, 6378137 * (1 - e2) / den**3

    def rear(self, lat, lon, heading):
        east, north = self.scales()
        yaw = radians(90 - heading + self.heading_bias)
        x = (
            radians(lon - self.lon) * east
            - self.forward * cos(yaw)
            + self.left * sin(yaw)
        )
        y = (
            radians(lat - self.lat) * north
            - self.forward * sin(yaw)
            - self.left * cos(yaw)
        )
        return x, y, atan2(sin(yaw), cos(yaw))


def checksum(payload):
    return f'{reduce(xor,payload.encode("ascii"),0):02X}'


def fields(line, kind):
    content, crc = line.strip().split("*")
    payload = content[1:]
    parts = payload.split(",")
    if (
        not content.startswith("$")
        or crc.upper() != checksum(payload)
        or len(parts[0]) != 5
        or not parts[0][:2].isalpha()
        or parts[0][2:] != kind
    ):
        raise ValueError("NMEA")
    return parts


def coordinate(raw, hemisphere, positive, negative):
    whole, _, fraction = raw.partition(".")
    if (
        len(whole) != (4 if positive == "N" else 5)
        or not whole.isdigit()
        or (fraction and not fraction.isdigit())
    ):
        raise ValueError("COORD")
    deg, minute = divmod(float(raw), 100)
    if hemisphere not in (positive, negative) or deg < 0 or not 0 <= minute < 60:
        raise ValueError("COORD")
    return (deg + minute / 60) * (1 if hemisphere == positive else -1)


class Receiver:
    def __init__(self, survey=Survey()):
        self.survey = survey
        self.last = None

    def fix(self, gga, hdt, stamp, heading_stamp, now):
        if (
            not all(
                type(t) in (float, int) and isfinite(t)
                for t in (stamp, heading_stamp, now)
            )
            or not 0 <= now - stamp <= 0.30
            or not 0 <= now - heading_stamp <= 0.30
            or abs(stamp - heading_stamp) > 0.05
        ):
            raise ValueError("STALE")
        try:
            g, h = fields(gga, "GGA"), fields(hdt, "HDT")
            lat = coordinate(g[2], g[3], "N", "S")
            lon = coordinate(g[4], g[5], "E", "W")
            heading = float(h[1])
            if len(g[1].split(".")[0]) != 6 or not g[1].replace(".", "", 1).isdigit():
                raise ValueError("UTC")
            hour, minute, second = int(g[1][:2]), int(g[1][2:4]), float(g[1][4:])
            utc = hour * 3600 + minute * 60 + second
            valid = (
                g[6] == "4"
                and int(g[7]) >= 8
                and 0 < float(g[8]) <= 2
                and 0 <= float(g[13]) <= 2
                and h[2] == "T"
                and 0 <= heading < 360
                and 0 <= hour < 24
                and 0 <= minute < 60
                and 0 <= second < 60
                and abs(lat) <= 90
                and abs(lon) <= 180
            )
        except (ValueError, IndexError, TypeError, AttributeError, OverflowError):
            raise ValueError("INVALID") from None
        if not valid:
            raise ValueError("NOT_FIXED")
        pose = self.survey.rear(lat, lon, heading)
        if not all(map(isfinite, pose)) or hypot(*pose[:2]) > 300:
            raise ValueError("OUTSIDE")
        if self.last:
            ts, u, (x, y, a) = self.last
            dt = stamp - ts
            age = (utc - u) % 86400
            if not 0 < dt <= 0.35 or not 0 < age <= 0.35 or abs(age - dt) > 0.08:
                raise ValueError("SEQUENCE")
            turn = atan2(sin(pose[2] - a), cos(pose[2] - a))
            if (
                hypot(pose[0] - x, pose[1] - y) > 3 * dt + 0.08
                or abs(turn) > 0.5 * dt + 0.02
            ):
                raise ValueError("JUMP")
        self.last = stamp, utc, pose
        return pose


def train_state(pose, angle, offset):
    x, y, t = pose
    hx, hy = x - offset * cos(t), y - offset * sin(t)
    return x, y, t, hx, hy, t, hx, hy, t - radians(angle)

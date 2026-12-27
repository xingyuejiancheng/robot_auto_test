"""NMEA sources. Only the simulator reads Gazebo truth."""

import random
from math import degrees, cos, sin
from ..algorithms.rtk import Survey, checksum


def sentence(line):
    return "$" + line + "*" + checksum(line)


def nmea_angle(value, width):
    deg = int(abs(value))
    return f"{deg:0{width}d}{(abs(value)-deg)*60:011.8f}"


class SimulatedRTK:
    def __init__(self, survey=Survey(), seed=506):
        self.survey = survey
        self.rng = random.Random(seed)

    def sample(self, stamp, truth, floating=False):
        x, y, t = truth[:3]
        cfg = self.survey
        east, north = cfg.scales()
        antenna_x = (
            x + cfg.forward * cos(t) - cfg.left * sin(t) + self.rng.gauss(0, 0.008)
        )
        antenna_y = (
            y + cfg.forward * sin(t) + cfg.left * cos(t) + self.rng.gauss(0, 0.008)
        )
        lat = cfg.lat + degrees(antenna_y / north)
        lon = cfg.lon + degrees(antenna_x / east)
        heading = (90 - degrees(t) + cfg.heading_bias + self.rng.gauss(0, 0.055)) % 360
        hh, ss = divmod(stamp, 3600)
        mm, ss = divmod(ss, 60)
        utc = f"{int(hh)%24:02d}{int(mm):02d}{ss:06.3f}"
        gga = sentence(
            f"GNGGA,{utc},{nmea_angle(lat,2)},{'N' if lat>=0 else 'S'},{nmea_angle(lon,3)},{'E' if lon>=0 else 'W'},{5 if floating else 4},20,0.7,20,M,0,M,0.5,0001"
        )
        return gga, sentence(f"GNHDT,{heading:.6f},T")


def paired(sentences):
    """Pair GGA and HDT once, using monotonic receive times in seconds."""
    pending = {}
    for stamp, raw in sentences:
        line = raw.strip()
        kind = line[3:6]
        if not line.startswith("$") or kind not in ("GGA", "HDT"):
            continue
        if kind in pending:
            raise ValueError("UNPAIRED")
        pending[kind] = (stamp, line)
        if len(pending) == 2:
            t, gga = pending["GGA"]
            h, hdt = pending["HDT"]
            pending.clear()
            yield dict(gga=gga, hdt=hdt, stamp=t, heading_stamp=h, now=stamp)
    if pending:
        raise ValueError("UNPAIRED")

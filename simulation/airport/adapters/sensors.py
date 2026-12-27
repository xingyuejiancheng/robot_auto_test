"""ROS message conversions and bounded timestamp alignment, independent of rclpy."""

from collections import deque
import json
from math import degrees, hypot, isfinite

from ..algorithms.rtk import Receiver, Survey
from ..application.cycle import Frame


def seconds(msg):
    t = msg.header.stamp
    return (t.sec * 1_000_000_000 + t.nanosec) / 1_000_000_000


def image(msg, cam):
    import numpy as np

    if (
        msg.encoding not in ("rgb8", "bgr8")
        or msg.width != cam["width_px"]
        or msg.height != cam["height_px"]
        or msg.step < 3 * msg.width
        or len(msg.data) != msg.height * msg.step
    ):
        raise ValueError("IMAGE_FORMAT")
    rows = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
    rgb = rows[:, : 3 * msg.width].reshape(msg.height, msg.width, 3)
    return rgb if msg.encoding == "rgb8" else rgb[:, :, ::-1].copy()


class Sensors:
    """Single-threaded. Every fix and load sample is consumed, including between images."""

    def __init__(self, profile):
        self.rx = Receiver(Survey(**profile["survey"]))
        self.cfg = profile["calibration"]
        self.frames = profile["frames"]
        self.timing = profile["timing"]
        self.last = {}
        self.fixes = deque(maxlen=32)
        self.scans = deque(maxlen=12)
        self.images = deque(maxlen=12)
        self.peak = None
        self.load_kn = 0.0
        self.used = (0.0, 0.0)
        self.wheel = None

    def push(self, key, msg, now):
        c = self.cfg
        if key == "rtk":
            data = json.loads(msg.data)
            if not isinstance(data, dict) or data.get("heading_fixed") is not True:
                raise ValueError("HEADING")
            stamp = data["stamp"]
            pose = self.rx.fix(
                data["gga"], data["hdt"], stamp, data["heading_stamp"], now
            )
            self.fixes.append((stamp, pose))
            self.last[key] = stamp
            return
        stamp = seconds(msg)
        if key == "wheel_estimate":
            self.wheel = (
                (stamp, msg.angle_deg)
                if msg.state == msg.VALID and isfinite(msg.angle_deg)
                else None
            )
            return
        if not 0 < stamp <= now or stamp <= self.last.get(key, 0):
            raise ValueError(key + ":STAMP")
        if key in self.frames:
            frame = msg.child_frame_id if key == "speed" else msg.header.frame_id
            if frame != self.frames[key]:
                raise ValueError(key + ":FRAME")
        if key == "laser":
            if not (
                isfinite(msg.angle_min)
                and isfinite(msg.angle_increment)
                and msg.angle_increment != 0
                and len(msg.ranges) >= 3
                and 0 <= msg.range_min < msg.range_max
                and any(
                    isfinite(r) and msg.range_min <= r <= msg.range_max
                    for r in msg.ranges
                )
            ):
                raise ValueError("SCAN")
            ranges = tuple(
                r if msg.range_min <= r <= msg.range_max else float("inf")
                for r in msg.ranges
            )
            self.scans.append((stamp, msg.angle_min, msg.angle_increment, ranges))
        elif key == "camera":
            self.images.append((stamp, image(msg, c["camera"])))
        elif key == "joint":
            if msg.name.count(c["joint_name"]) != 1:
                raise ValueError("JOINT")
            joint = msg.position[msg.name.index(c["joint_name"])]
            self.angle = degrees(joint - c["joint_zero_rad"]) * c["joint_sign"]
            if not isfinite(self.angle):
                raise ValueError("JOINT")
        elif key == "speed":
            self.speed = msg.twist.twist.linear.x * c["speed_scale"]
            if not isfinite(self.speed):
                raise ValueError("SPEED")
        elif key == "load":
            force = msg.wrench.force
            kn = (
                hypot(force.x - c["load_zero_x_n"], force.y - c["load_zero_y_n"]) / 1000
            )
            if not isfinite(kn):
                raise ValueError("LOAD")
            self.load_kn = kn
            self.peak = max(self.peak or 0.0, kn)
        else:
            raise ValueError(key)
        self.last[key] = stamp

    def frame(self, now):
        """Wait for a fresh, unused pair. No timestamp substitution or forward fill."""
        t = self.timing
        for key in ("rtk", "load", "joint", "speed", "laser", "camera"):
            limit = t["image_age"] if key in ("laser", "camera") else t["state_age"]
            if key not in self.last or not 0 <= now - self.last[key] <= limit:
                raise ValueError(key + ":MISSING_OR_STALE")
        if self.peak is None:
            return None
        for scan in reversed(self.scans):
            if scan[0] <= self.used[0] or now - scan[0] > t["image_age"]:
                break
            rgb = min(
                (
                    im
                    for im in self.images
                    if im[0] > self.used[1] and now - im[0] <= t["image_age"]
                ),
                key=lambda im: abs(im[0] - scan[0]),
                default=None,
            )
            if rgb is None or abs(rgb[0] - scan[0]) > t["pair_skew"]:
                continue
            stamp, pose = min(self.fixes, key=lambda fix: abs(fix[0] - scan[0]))
            if abs(stamp - scan[0]) > t["pose_skew"]:
                continue
            self.used = scan[0], rgb[0]
            sample = Frame(
                now,
                self.fixes[-1][1],
                pose,
                scan,
                rgb,
                self.last["load"],
                self.angle,
                self.peak,
                self.speed,
            )
            self.peak = None
            return sample
        return None

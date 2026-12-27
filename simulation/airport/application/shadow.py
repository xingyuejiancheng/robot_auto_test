"""Read-only commissioning. No Nav2, TF, motion publishers or actuator clients."""

import argparse
from collections import deque
from dataclasses import asdict
import json
from pathlib import Path

from ..adapters.sensors import Sensors
from ..algorithms.perception import Fusion
from .cycle import Cycle
from .profile import load


class Observer:
    def __init__(self, profile, fusion):
        self.sensors = Sensors(profile)
        self.cycle = Cycle(profile, fusion)
        self.guard = self.cycle.guard
        self.reason = None
        self.started = None
        self.last_pair = None

    def fault(self, reason):
        self.reason = self.reason or reason
        self.guard.trip = self.guard.trip or "SENSOR"

    def receive(self, key, msg, now):
        try:
            self.sensors.push(key, msg, now)
            # Do not discard brief load/angle excursions between camera frames.
            if key in ("joint", "load"):
                self.guard.update(
                    getattr(self.sensors, "angle", 0.0), self.sensors.load_kn
                )
        except (TypeError, ValueError, IndexError, KeyError, OverflowError) as exc:
            self.fault(f"{key}: {exc}")

    def poll(self, now):
        if self.started is None:
            self.started = now
        data = dict(stamp=now, mode="READ_ONLY", status="WAITING")
        try:
            frame = self.sensors.frame(now)
        except ValueError as exc:
            data["waiting_for"] = str(exc)
            if self.last_pair is not None or now - self.started > 5:
                self.fault(str(exc))
            frame = None
        if frame is not None:
            decision = self.cycle.step(frame)
            self.last_pair = now
            data.update(
                status="OBSERVING",
                pose=frame.fix,
                speed_mps=frame.speed,
                over_limit=abs(frame.speed) > self.guard.speed_limit,
                braking_estimate_m=self.guard.braking_distance(frame.speed),
                angle_deg=frame.angle_deg,
                peak_kn=frame.peak_kn,
                age_s={
                    k: now - v
                    for k, v in dict(
                        self.sensors.last, laser=frame.scan[0], camera=frame.rgb[0]
                    ).items()
                },
                skew_s=frame.scan[0] - frame.rgb[0],
                tracks=[asdict(t) for t in decision.tracks],
                hits=decision.hits,
            )
            wheel = self.sensors.wheel
            if wheel and 0 <= now - wheel[0] <= self.sensors.timing["image_age"]:
                data["wheel_deg"] = wheel[1]
                data["wheel_stamp"] = wheel[0]
        elif self.last_pair is None:
            if now - self.started > 5:
                self.fault("NO_MATCHED_PAIR")
        elif now - self.last_pair > self.sensors.timing["image_age"]:
            self.fault("NO_MATCHED_PAIR")
        elif not self.guard.trip:
            return None
        if self.guard.trip:
            data.update(status="LATCHED", trip=self.guard.trip, reason=self.reason)
        data["warnings"] = sorted(self.guard.warnings)
        return data


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--profile", type=Path, required=True)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--replay", action="store_true")
    args = parser.parse_args()
    profile = load(args.profile, "real")
    observer = Observer(profile, Fusion(profile["calibration"]))

    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import WrenchStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Image, JointState, LaserScan
    from std_msgs.msg import String

    types = dict(
        rtk=String,
        laser=LaserScan,
        camera=Image,
        speed=Odometry,
        joint=JointState,
        load=WrenchStamped,
    )
    if profile["topics"]["wheel_estimate"]:
        from tug_interfaces.msg import WheelEstimate

        types["wheel_estimate"] = WheelEstimate

    stream = args.output.open("x") if args.output else None
    if stream:
        print(
            json.dumps(dict(profile=profile, replay=args.replay)),
            file=stream,
            flush=True,
        )
    rclpy.init(args=["--ros-args", "-p", "use_sim_time:=true"] if args.replay else [])
    node = rclpy.create_node("tow_observer")

    def now():
        return node.get_clock().now().nanoseconds / 1_000_000_000

    # During bag playback a sensor callback can precede the next /clock tick.
    # Process the batch only once ROS time advances, still using original stamps.
    pending = deque(maxlen=128)

    def receive(key, msg):
        if not args.replay:
            observer.receive(key, msg, now())
            return
        if len(pending) == pending.maxlen:
            observer.fault("REPLAY_QUEUE_FULL")
        pending.append((now(), key, msg))

    def tick():
        current = now()
        while pending and pending[0][0] < current:
            _, key, msg = pending.popleft()
            observer.receive(key, msg, current)
        row = observer.poll(current)
        if row is not None:
            print(json.dumps(row, allow_nan=False), file=stream, flush=True)

    try:
        for key, msgtype in types.items():
            node.create_subscription(
                msgtype,
                profile["topics"][key],
                lambda msg, k=key: receive(k, msg),
                qos_profile_sensor_data,
            )
        node.create_timer(0.02, tick)
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if stream:
            stream.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

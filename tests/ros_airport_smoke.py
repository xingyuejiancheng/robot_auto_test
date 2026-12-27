"""Run manually in an isolated Jazzy domain. Synthetic publishers, no motion."""

import argparse
import json
from pathlib import Path
import signal
import subprocess
import tempfile
import time

from test_platform import fixture
from simulation.airport.adapters.rtk import SimulatedRTK


def main():
    import rclpy
    from geometry_msgs.msg import WrenchStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Image, JointState, LaserScan
    from std_msgs.msg import String

    parser = argparse.ArgumentParser()
    parser.add_argument("--replay", action="store_true")
    args = parser.parse_args()
    rclpy.init(args=[])
    node = rclpy.create_node("synthetic_sensor_test")
    profile = fixture()
    messages = dict(
        rtk=String(),
        laser=LaserScan(),
        camera=Image(),
        speed=Odometry(),
        joint=JointState(),
        load=WrenchStamped(),
    )
    for key, message in messages.items():
        if key != "rtk":
            message.header.frame_id = profile["frames"].get(key, "base_link")
    laser = messages["laser"]
    laser.range_min, laser.range_max, laser.angle_increment = 0.1, 25.0, 0.03
    laser.ranges = [4.0] * 6
    camera = messages["camera"]
    camera.width, camera.height, camera.step = 64, 32, 192
    camera.encoding, camera.data = "rgb8", bytes(camera.step * camera.height)
    messages["speed"].child_frame_id = "base_link"
    messages["joint"].name = ["nose"]
    messages["joint"].position = [0.12]
    messages["load"].wrench.force.x = 3100.0
    messages["load"].wrench.force.y = 4200.0
    pubs = {
        k: node.create_publisher(type(m), profile["topics"][k], 5)
        for k, m in messages.items()
    }
    if args.replay:
        from rosgraph_msgs.msg import Clock

        clock = node.create_publisher(Clock, "/clock", 5)
    source = SimulatedRTK()
    with tempfile.TemporaryDirectory() as root:
        cfg, output = Path(root) / "fixture.json", Path(root) / "session.jsonl"
        cfg.write_text(json.dumps(profile))
        proc = subprocess.Popen(
            [
                "ros2",
                "launch",
                "simulation/airport/launch/real.launch.py",
                f"profile:={cfg}",
                f"replay:={str(args.replay).lower()}",
                f"output:={output}",
            ]
        )
        try:
            deadline = time.monotonic() + 20
            while not all(p.get_subscription_count() for p in pubs.values()):
                if proc.poll() is not None or time.monotonic() > deadline:
                    raise RuntimeError("observer did not subscribe")
                time.sleep(0.02)
            assert not node.get_publishers_info_by_topic("/cmd_vel")
            for i in range(12):
                stamp = (
                    rclpy.time.Time(nanoseconds=10_000_000_000 + i * 70_000_000)
                    if args.replay
                    else node.get_clock().now()
                )
                t = stamp.nanoseconds / 1_000_000_000
                gga, hdt = source.sample(t, (0.0, 0.0, 0.0))
                messages["rtk"].data = json.dumps(
                    dict(gga=gga, hdt=hdt, stamp=t, heading_stamp=t, heading_fixed=True)
                )
                for key, msg in messages.items():
                    if key != "rtk":
                        msg.header.stamp = stamp.to_msg()
                    pubs[key].publish(msg)
                if args.replay:
                    time.sleep(0.015)
                    clock.publish(Clock(clock=stamp.to_msg()))
                time.sleep(0.07)
            if args.replay:
                clock.publish(Clock(clock=rclpy.time.Time(seconds=12).to_msg()))
            time.sleep(0.4)
            rows = [json.loads(line) for line in output.read_text().splitlines()][1:]
            good = [r for r in rows if r["status"] == "OBSERVING"]
            assert len(good) >= 3 and good[-1]["peak_kn"] == 5.0, rows[-3:]
            assert rows[-1]["status"] == "LATCHED" and rows[-1]["trip"] == "SENSOR"
            print("Observed", len(good), "pairs and latched on silence")
        finally:
            proc.send_signal(signal.SIGINT)
            proc.wait(timeout=15)
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()

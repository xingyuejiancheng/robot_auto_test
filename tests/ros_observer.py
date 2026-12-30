"""Exercise an isolated ROS 2 subscriber with a synthetic, non-control topic.

Run inside the ROS 2 runner as documented in docs/workbench.md. This test has
a publisher. The actual capture command in the child process stays read-only.
"""
import json
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
from time import monotonic
import uuid

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from workbench.capture import demo
from workbench.core import example


def main():
    # Discovery is intentionally limited to this host. Each run has its own
    # random topic, no remappings, and only the fixture type can be sent.
    os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    import rclpy
    from std_msgs.msg import String

    rclpy.init(args=[])
    node = rclpy.create_node("towlab_fixture", enable_rosout=False, start_parameter_services=False)
    try:
        topic = "/towlab/synthetic_" + uuid.uuid4().hex
        publisher = node.create_publisher(String, topic, 50)
        with TemporaryDirectory() as tmp:
            folder = Path(tmp)
            demo(folder)
            output = folder / "run.json"
            command = [sys.executable, "-m", "workbench.capture", "--manifest",
                       str(folder / "manifest.json"), "--output", str(output),
                       "--ros-topic", topic, "--seconds", "25"]
            with subprocess.Popen(command, cwd=ROOT) as child:
                try:
                    deadline = monotonic() + 20
                    while not publisher.get_subscription_count():
                        if child.poll() is not None or monotonic() >= deadline:
                            raise RuntimeError("Observer unavailable during ROS 2 discovery")
                        rclpy.spin_once(node, timeout_sec=0.1)
                    lines = (folder / "stream.jsonl").read_text(encoding="utf-8").splitlines()
                    for line in lines:
                        publisher.publish(String(data=line))
                    if child.wait(timeout=12):
                        raise RuntimeError("Capture failed")
                finally:
                    if child.poll() is None:
                        child.kill()
            run = json.loads(output.read_text(encoding="utf-8"))
            if (run["source"] != "synthetic" or run["outcome"] != "arrived"
                    or not run["passed"] or run["metrics"]["distance"] != 6
                    or run["frames"] != [dict(f, clearance=None) for f in example()["frames"]]):
                raise ValueError("Unexpected telemetry or verdict")
            print(f"Verified {len(run['frames'])} frames and the terminal message via ROS 2")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

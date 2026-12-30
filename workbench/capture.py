"""Passive recorder for an isolated test rig. Never writes control messages.

A test owner supplies geometry and acceptance criteria in a manifest. The
observed stream supplies measurements and outcome, not the expected verdict.
"""
import argparse
import json
from pathlib import Path
import sys
from time import monotonic

from .core import MAX_FRAMES, MAX_RECORD, example, imported, require, strict_json

LINE = 8192


def records(stream):
    while True:
        line = stream.readline(LINE + 1)
        if not line:
            return
        yield line


def ros_messages(topic, seconds):
    # Optional dependency only when subscribing, no publishers or parameter API.
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String
    from queue import Queue

    q = Queue()
    rclpy.init(args=[])
    node = Node("towlab_observer", enable_rosout=False, start_parameter_services=False)
    try:
        node.create_subscription(String, topic, lambda message: q.put(message.data.encode()), 50)
        deadline = monotonic() + seconds
        while rclpy.ok() and monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
            while not q.empty():
                yield q.get()
        raise ValueError("采集超时，未收到终态")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def read_trace(manifest, stream):
    require(isinstance(manifest, dict) and set(manifest) ==
            {"source", "name", "version", "config", "expected"}, "清单字段不完整或包含实测值")
    frames, events = [], []
    size = 0
    for index, line in enumerate(stream):
        size += len(line)
        require(len(line) <= LINE and size <= MAX_RECORD, "采集超过单行或总大小限制")
        msg = strict_json(line)
        require(isinstance(msg, dict) and type(msg.get("seq")) is int
                and msg["seq"] == index, f"第 {index} 条序列号不连续")
        if "outcome" in msg:
            require(set(msg) == {"seq", "outcome"}, "终态消息有多余字段")
            return imported(dict(manifest, outcome=msg["outcome"], frames=frames, events=events))
        require(set(msg) in ({"seq", "frame"}, {"seq", "event"}), "需要采样帧或事件")
        if "frame" in msg:
            frames.append(msg["frame"])
        else:
            events.append(msg["event"])
        require(len(frames) <= MAX_FRAMES and len(events) <= 256, "采样或事件超限")
    raise ValueError("采集结束，缺少终态消息")


def demo(folder):
    folder.mkdir(exist_ok=True, parents=True)
    data = example()
    frames = data.pop("frames")
    data.pop("events")
    outcome = data.pop("outcome")
    with (folder / "manifest.json").open("x", encoding="utf-8") as f:
        json.dump(data, f, indent=2, ensure_ascii=False)
    with (folder / "stream.jsonl").open("x", encoding="utf-8") as f:
        for i, frame in enumerate(frames):
            print(json.dumps(dict(seq=i, frame=frame)), file=f)
        print(json.dumps(dict(seq=len(frames), outcome=outcome)), file=f)


def main():
    p = argparse.ArgumentParser(description="单向记录台架遥测，不下发任何设备指令")
    p.add_argument("--demo", type=Path, help="生成合成清单和数据流")
    p.add_argument("--manifest", type=Path)
    p.add_argument("--output", type=Path)
    source = p.add_mutually_exclusive_group()
    source.add_argument("--input", type=Path, help="JSONL 文件，缺省读取标准输入")
    source.add_argument("--ros-topic", help="可选 ROS 2 std_msgs/String 序列")
    p.add_argument("--seconds", type=int, default=120)
    args = p.parse_args()
    if args.demo:
        return demo(args.demo)
    if not args.manifest or not args.output or not 1 <= args.seconds <= 3600:
        p.error("需要 --manifest 和 --output，采集时长为 1 到 3600 秒")
    manifest = strict_json(args.manifest.read_bytes())
    if args.ros_topic:
        stream = ros_messages(args.ros_topic, args.seconds)
        try:
            run = read_trace(manifest, stream)
        finally:
            stream.close()
    elif args.input:
        with args.input.open("rb") as f:
            run = read_trace(manifest, records(f))
    else:
        run = read_trace(manifest, records(sys.stdin.buffer))
    with args.output.open("x", encoding="utf-8") as f:
        json.dump(run, f, ensure_ascii=False, allow_nan=False)
    print(run["diagnosis"])
    sys.exit(0 if run["passed"] else 1)


if __name__ == "__main__":
    try:
        main()
    except (ValueError, OSError, ImportError) as error:
        print(error, file=sys.stderr)
        sys.exit(2)

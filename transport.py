"""NDJSON worker. The external client never creates a device endpoint."""
import json
import os
from queue import Queue, Empty
import sys
from time import monotonic, sleep


def emit(kind, payload, **extra):
    print(json.dumps(dict(type=kind, payload=payload, **extra)), flush=True)


def exchange(transport, send, receive, stream):
    seen = set()
    emit("environment_ready", {"transport": transport})
    for line in stream:
        step = json.loads(line)
        request = step["request"]
        deadline = monotonic() + step["timeoutMs"] / 1000
        send(json.dumps(request))
        emit("sent", request)
        while True:
            remaining = deadline - monotonic()
            if remaining <= 0:
                raise TimeoutError("No matching reply")
            try:
                raw = receive(remaining)
            except Empty as error:
                raise TimeoutError("No matching reply") from error
            if raw is None:
                continue
            reply = json.loads(raw)
            identity = reply.get("requestId")
            if identity == request["requestId"]:
                seen.add(identity)
                emit("received", reply)
                break
            emit("ignored", reply, reason="duplicate" if identity in seen else "unmatched")


def mqtt(cfg, device, serve):
    from paho.mqtt import client

    command, response = cfg["commandTopic"], cfg["responseTopic"]
    qos = cfg.get("qos", 1)
    replies = Queue()
    active = []

    def connect(topic, handler):
        conn = client.Client(client.CallbackAPIVersion.VERSION2)
        if cfg.get("tls"):
            conn.tls_set()
        if os.getenv("MQTT_USER"):
            conn.username_pw_set(os.environ["MQTT_USER"], os.getenv("MQTT_PASSWORD"))
        ready = Queue()

        def subscribe(c, _, flags, reason, properties):
            if reason.is_failure:
                ready.put(False)
            else:
                c.subscribe(topic, qos=qos)

        conn.on_connect = subscribe
        conn.on_subscribe = lambda c, u, mid, codes, p: ready.put(not any(x.is_failure for x in codes))
        conn.on_message = lambda c, u, m: handler(c, m.payload) if not m.retain else None
        conn.connect(cfg.get("host", os.getenv("MQTT_HOST", "localhost")), cfg.get("port", 1883))
        active.append(conn)
        conn.loop_start()
        if not ready.get(timeout=8):
            raise RuntimeError("MQTT connection or subscription rejected")
        return conn

    try:
        if device:
            connect(command, lambda c, raw: c.publish(response, device.reply(raw), qos=qos))
        if serve:
            print("ready", flush=True)
            while True:
                sleep(1)
        tester = connect(response, lambda c, raw: replies.put(raw))

        def send(raw):
            result = tester.publish(command, raw, qos=qos)
            if result.rc != client.MQTT_ERR_SUCCESS:
                raise RuntimeError(client.error_string(result.rc))

        exchange("mqtt", send, lambda timeout: replies.get(timeout=timeout), sys.stdin)
    finally:
        for conn in active:
            conn.disconnect()
            conn.loop_stop()


def ros2(cfg, device, serve):
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from std_msgs.msg import String

    rclpy.init(args=[])
    executor = SingleThreadedExecutor()
    nodes = []

    def node(role):
        n = rclpy.create_node(cfg["namespace"] + "_" + role)
        nodes.append(n)
        executor.add_node(n)
        return n

    command, response = cfg["commandTopic"], cfg["responseTopic"]
    try:
        if device:
            robot = node("device")
            pub = robot.create_publisher(String, response, 10)
            robot.create_subscription(String, command, lambda m: pub.publish(String(data=device.reply(m.data))), 10)
        if serve:
            print("ready", flush=True)
            executor.spin()
            return
        tester = node("tester")
        sender = tester.create_publisher(String, command, 10)
        replies = Queue()
        sub = tester.create_subscription(String, response, lambda msg: replies.put(msg.data), 10)
        deadline = monotonic() + cfg.get("startupMs", 20000) / 1000
        while not (sender.get_subscription_count() and sub.get_publisher_count()):
            if monotonic() >= deadline:
                raise TimeoutError("ROS discovery failed")
            executor.spin_once(timeout_sec=0.05)

        def receive(timeout):
            if replies.empty():
                executor.spin_once(timeout_sec=min(timeout, 0.05))
            return None if replies.empty() else replies.get()

        exchange("ros2", lambda raw: sender.publish(String(data=raw)), receive, sys.stdin)
    finally:
        executor.shutdown()
        for n in nodes:
            n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main():
    serve = sys.argv[1] == "--device"
    if serve:
        with open(sys.argv[2], encoding="utf8") as f:
            cfg = json.load(f)
        cfg["namespace"] = "standalone"
        os.environ["ROS_DOMAIN_ID"] = str(cfg.get("rosDomainId", 0))
    else:
        cfg = json.loads(os.environ["TARGET_JSON"])
    if cfg["transport"] == "nav2" and not serve:
        from src.navigation import navigate
        return navigate(cfg, emit)
    device = None
    if serve or cfg["mode"] == "transport":
        from simulators.robot import Robot
        device = Robot(cfg.get("profile"))
    prefix = ("/" if cfg["transport"] == "ros2" else "") + cfg["namespace"]
    cfg.setdefault("commandTopic", prefix + "/command")
    cfg.setdefault("responseTopic", prefix + "/response")
    {"mqtt": mqtt, "ros2": ros2}[cfg["transport"]](cfg, device, serve)


if __name__ == "__main__":
    try:
        main()
    except TimeoutError as exc:
        print(str(exc), file=sys.stderr)
        sys.exit(124)

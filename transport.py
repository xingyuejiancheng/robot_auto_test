"""Synthetic ROS 2 and MQTT request/reply fixtures."""
import json
import os
from queue import Queue
import sys
from time import monotonic


def emit(event, payload):
    print(json.dumps({"type": event, "payload": payload}), flush=True)


def reply(request):
    accepted = request.get("command") == "start" and request.get("route") == "demo-loop"
    return {
        "requestId": request["requestId"],
        "command": request["command"],
        "status": "accepted" if accepted else "rejected",
    }


def ros2(namespace, requests):
    import rclpy
    from std_msgs.msg import String

    def message(payload):
        return String(data=json.dumps(payload))

    rclpy.init()
    tester = rclpy.create_node(namespace + "_tester")
    device = rclpy.create_node(namespace + "_device")
    command_topic = "/" + namespace + "/command"
    response_topic = "/" + namespace + "/response"
    command = tester.create_publisher(String, command_topic, 10)
    response = device.create_publisher(String, response_topic, 10)
    def handle_command(msg):
        response.publish(message(reply(json.loads(msg.data))))

    device.create_subscription(String, command_topic, handle_command, 10)
    received = []
    tester.create_subscription(
        String, response_topic, lambda msg: received.append(json.loads(msg.data)), 10
    )
    try:
        deadline = monotonic() + 12
        while not (command.get_subscription_count() and response.get_subscription_count()):
            if monotonic() >= deadline:
                raise TimeoutError("ROS 2 discovery did not complete")
            rclpy.spin_once(tester, timeout_sec=0.05)
            rclpy.spin_once(device, timeout_sec=0.05)
        emit("environment_ready", {"transport": "ros2"})
        for request in requests:
            command.publish(message(request))
            emit("sent", request)
            deadline = monotonic() + 12
            while not received:
                if monotonic() >= deadline:
                    raise TimeoutError("ROS 2 reply did not arrive")
                rclpy.spin_once(device, timeout_sec=0.05)
                rclpy.spin_once(tester, timeout_sec=0.05)
            emit("received", received.pop(0))
    finally:
        device.destroy_node()
        tester.destroy_node()
        rclpy.shutdown()


def mqtt(namespace, requests):
    from paho.mqtt import client

    host = os.environ.get("MQTT_HOST", "localhost")
    command = namespace + "/command"
    response = namespace + "/response"
    device = client.Client(client.CallbackAPIVersion.VERSION2)
    tester = client.Client(client.CallbackAPIVersion.VERSION2)
    received = Queue()
    subscriptions = Queue()

    def subscribed(_client, _userdata, _mid, reason_codes, _properties):
        subscriptions.put(not any(code.is_failure for code in reason_codes))

    device.on_subscribe = tester.on_subscribe = subscribed
    device.on_message = lambda conn, _, msg: conn.publish(
        response, json.dumps(reply(json.loads(msg.payload))), qos=1
    )
    tester.on_message = lambda _conn, _, msg: received.put(json.loads(msg.payload))
    active = []
    try:
        for conn, topic in ((device, command), (tester, response)):
            conn.connect(host, 1883)
            active.append(conn)
            conn.loop_start()
            conn.subscribe(topic, qos=1)
        for _ in range(2):
            if not subscriptions.get(timeout=5):
                raise RuntimeError("MQTT subscription rejected")
        emit("environment_ready", {"transport": "mqtt"})
        for request in requests:
            tester.publish(command, json.dumps(request), qos=1)
            emit("sent", request)
            emit("received", received.get(timeout=5))
    finally:
        for conn in active:
            conn.disconnect()
            conn.loop_stop()


if __name__ == "__main__":
    transport, namespace = sys.argv[1:]
    {"ros2": ros2, "mqtt": mqtt}[transport](namespace, map(json.loads, sys.stdin))

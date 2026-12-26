import io
import json
import unittest
from contextlib import redirect_stdout
from queue import Empty
from transport import exchange
from simulators.robot import Robot


class Messages(unittest.TestCase):
    def test_correlation(self):
        replies = iter(["old", "a", "a", "b"])
        requests = [json.dumps({"request": {"requestId": i}, "timeoutMs": 100}) for i in "ab"]
        with redirect_stdout(io.StringIO()) as output:
            exchange("mqtt", lambda _: None, lambda _: json.dumps({"requestId": next(replies)}), requests)
        events = list(map(json.loads, output.getvalue().splitlines()))
        self.assertEqual([e["reason"] for e in events if e["type"] == "ignored"], ["unmatched", "duplicate"])
        self.assertEqual([e["payload"]["requestId"] for e in events if e["type"] == "received"], ["a", "b"])

    def test_no_response(self):
        def empty(_):
            raise Empty()
        with self.assertRaises(TimeoutError), redirect_stdout(io.StringIO()):
            exchange("mqtt", lambda _: None, empty, ['{"request":{"requestId":"a"},"timeoutMs":2}'])

    def test_legacy(self):
        for profile, route in [("trailbot@1.0", "legacy-loop"), ("dockbot@1.0", "legacy-dock")]:
            device = Robot(profile)
            for i, path in enumerate(["unknown", route]):
                reply = device.reply(json.dumps(dict(command="start", requestId=i, route=path)))
                self.assertEqual(json.loads(reply)["status"], ["rejected", "accepted"][i])

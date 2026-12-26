"""Independent device model. Does not import scenario expectations."""
from functools import lru_cache
import json


class Robot:
    def __init__(self, profile):
        self.state = "IDLE"
        self.route = {"trailbot@1.0": "legacy-loop", "dockbot@1.0": "legacy-dock"}.get(profile, "demo-loop")

    @lru_cache(maxsize=256)
    def reply(self, raw):
        request = json.loads(raw)
        command = request["command"]
        target = None
        if command == "status":
            target = self.state
        elif command == "start" and self.state in ("IDLE", "CANCELLED") and request.get("route") == self.route:
            target = "RUNNING"
        elif command == "cancel" and self.state in ("RUNNING", "PAUSED"):
            target = "CANCELLED"
        elif command == "pause" and self.state == "RUNNING":
            target = "PAUSED"
        elif command == "resume" and self.state == "PAUSED":
            target = "RUNNING"
        self.state = target or self.state
        return json.dumps(dict(requestId=request["requestId"], command=command,
                               state=self.state, status="accepted" if target else "rejected"))

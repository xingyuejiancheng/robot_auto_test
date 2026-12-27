"""Project lidar clusters into the rectified, level RGB camera. No actor metadata."""

from pathlib import Path
from math import cos, sin, isfinite, tan
import json
from .vehicle import SCANNER_X, HFOV, HEIGHT
from .safety import detect


def cloud(pose, scan, laser=None):
    _, start, step, ranges = scan
    x, y, a = pose
    forward, left, yaw, near, far = SCANNER_X, 0.0, 0.0, 0.1, 44.95
    if laser:
        forward, left, yaw = laser["x"], laser["y"], laser["yaw"]
        near, far = laser["min_range"], laser["max_range"]
    x += forward * cos(a) - left * sin(a)
    y += forward * sin(a) + left * cos(a)
    a += yaw
    return [
        (
            x + r * cos(a + start + i * step),
            y + r * sin(a + start + i * step),
        )
        for i, r in enumerate(ranges)
        if isfinite(r) and near < r < far
    ]


def projection(shape, pose, point, camera=None):
    h, w = shape[:2]
    x, y, a = pose
    forward, left, yaw, height = SCANNER_X, 0.0, 0.0, HEIGHT
    fx = fy = w / (2 * tan(HFOV / 2))
    cx, cy = w / 2, h / 2
    if camera:
        forward, left, yaw, height = (camera[k] for k in ("x", "y", "yaw", "height"))
        fx, fy, cx, cy = (camera[k] for k in ("fx", "fy", "cx", "cy"))
    dx = point[0] - x - forward * cos(a) + left * sin(a)
    dy = point[1] - y - forward * sin(a) - left * cos(a)
    a += yaw
    z = dx * cos(a) + dy * sin(a)
    if z < 2:
        return None
    u = cx + (dx * sin(a) - dy * cos(a)) * fx / z
    left, right = round(u - 0.65 * fx / z), round(u + 0.65 * fx / z)
    top, bottom = round(cy + (height - 1.98) * fy / z), round(cy + height * fy / z)
    if 0 <= left < right <= w and 0 <= top < bottom <= h:
        return [left, top, right, bottom]


def features(image, pose, point, camera=None):
    import cv2
    import numpy as np

    box = projection(image.shape, pose, point, camera)
    if box is None:
        return None
    left, top, right, bottom = box
    crop = cv2.resize(
        image[top:bottom, left:right], (6, 12), interpolation=cv2.INTER_AREA
    )
    return (crop.astype(np.float32).flatten() / 255.0, [left, top, right, bottom])


class Fusion:
    def __init__(self, calibration=None):
        self.calibration = calibration or {}
        import numpy as np

        import cv2

        self.hog = cv2.HOGDescriptor()
        self.hog.setSVMDetector(cv2.HOGDescriptor_getDefaultPeopleDetector())
        model = json.loads(Path(__file__).with_name("worker.json").read_text())
        self.w = np.array(model["weights"])
        self.b = model["bias"]

    def project(self, pose, scan, rgb, objects):
        import cv2

        candidates = detect(cloud(pose, scan, self.calibration.get("laser")), objects)
        hits = []
        for p in candidates:
            roi = features(rgb, pose, p, self.calibration.get("camera"))
            if roi is not None:
                v, box = roi
                # Reject flat regions, including uniform terminal facade returns.
                contrast = float(v.reshape(-1, 3).std(axis=0).max())
                score = float(v @ self.w + self.b)
                # Independent generic pedestrian SVM on lidar proposals. Keep
                # its verdict separate for evaluation on small synthetic figures.
                l, u, r, d = box
                patch = cv2.resize(rgb[u:d, l:r], (64, 128))
                locations, _ = self.hog.detect(cv2.cvtColor(patch, cv2.COLOR_RGB2GRAY))
                hits.append(
                    dict(
                        position=p,
                        hog=bool(len(locations)),
                        box=box,
                        score=score if contrast > 0.07 else min(0.0, score),
                    )
                )
        return candidates, hits

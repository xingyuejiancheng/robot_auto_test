"""Project lidar clusters into the co-located RGB camera. No actor metadata."""

from pathlib import Path
from math import cos, sin, isfinite, tan
import json
from .vehicle import SCANNER_X, HFOV, HEIGHT
from .safety import detect


def cloud(pose, scan):
    _, start, step, ranges = scan
    x, y, a = pose
    return [
        (
            x + SCANNER_X * cos(a) + r * cos(a + start + i * step),
            y + SCANNER_X * sin(a) + r * sin(a + start + i * step),
        )
        for i, r in enumerate(ranges)
        if isfinite(r) and 0.1 < r < 44.95
    ]


def features(image, pose, point):
    import cv2
    import numpy as np

    x, y, a = pose
    dx, dy = point[0] - x, point[1] - y
    z = dx * cos(a) + dy * sin(a) - SCANNER_X
    if z < 2:
        return None
    h, w = image.shape[:2]
    scale = w / (2 * tan(HFOV / 2) * z)
    u = w / 2 + (dx * sin(a) - dy * cos(a)) * scale
    left, right = round(u - 0.65 * scale), round(u + 0.65 * scale)
    top, bottom = round(h / 2 + (HEIGHT - 1.98) * scale), round(h / 2 + HEIGHT * scale)
    if left < 0 or right > w or bottom > h or top < 0:
        return None
    crop = cv2.resize(
        image[top:bottom, left:right], (6, 12), interpolation=cv2.INTER_AREA
    )
    return (crop.astype(np.float32).flatten() / 255.0, [left, top, right, bottom])


class Fusion:
    def __init__(self):
        import numpy as np

        import cv2

        self.hog = cv2.HOGDescriptor()
        self.hog.setSVMDetector(cv2.HOGDescriptor_getDefaultPeopleDetector())
        model = json.loads(Path(__file__).with_name("worker.json").read_text())
        self.w = np.array(model["weights"])
        self.b = model["bias"]

    def project(self, pose, scan, rgb, objects):
        import cv2

        candidates = detect(cloud(pose, scan), objects)
        hits = []
        for p in candidates:
            roi = features(rgb, pose, p)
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

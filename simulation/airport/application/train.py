"""Generate a small reproducible, fixture-specific worker vs. equipment classifier."""

from pathlib import Path
from random import Random
import sys, json
import numpy as np
from ..adapters.world import world, worker
from ..adapters.physics import Rig
from ..algorithms.perception import features, cloud, detect
from ..assets import prepare


def collect(root, dummy):
    rng = Random(343 if dummy else 902)
    start = (17, 0)
    file = world(prepare(), root, [], start)
    if dummy:
        import xml.etree.ElementTree as ET

        doc = ET.parse(file)
        w = doc.find("world")
        w.remove(w.find("model[@name='walker']"))
        w.append(ET.fromstring(worker(*start, dummy=True)))
        doc.write(file)
    rig = Rig(file, start)
    rows = []
    try:
        for i in range(96):
            pos = (rng.uniform(11, 32), rng.uniform(-20, 20))
            rig.advance(0, 0, pos)
            pose = rig.sensor_pose
            for p in detect(cloud(pose, rig.scan), []):
                roi = features(rig.rgb[1], pose, p)
                if roi is not None:
                    rows.append([i, *roi[0].tolist()])
    finally:
        rig.close()
    np.save(root / "samples.npy", np.array(rows))
    print("collected", len(rows))


def fit(root):
    x, y = [], []
    for name, label in [("workers", 1), ("bins", -1)]:
        rows = np.load(root / name / "samples.npy")
        x.extend(rows)
        y.extend([label] * len(rows))
    x = np.array(x)
    train = x[:, 0] % 4 != 0
    x = x[:, 1:]
    y = np.array(y)
    mean = x[train].mean(axis=0)
    d = x[train] - mean
    w = np.linalg.solve(d.T @ d + np.eye(x.shape[1]) * 0.2, d.T @ y[train])
    b = float(-mean @ w)
    good = ((x @ w + b) * y) > 0
    print("held out", sum(good[~train]), "/", sum(~train))
    if np.mean(good[~train]) < 0.9:
        raise ValueError("validation failed")
    (root / "worker.json").write_text(
        json.dumps(
            dict(
                weights=w.round(7).tolist(),
                bias=b,
                training=int(sum(train)),
                validation=int(sum(~train)),
                correct=int(sum(good[~train])),
            )
        )
    )


if __name__ == "__main__":
    action, folder = sys.argv[1:]
    if action == "fit":
        fit(Path(folder))
    else:
        collect(Path(folder) / action, action == "bins")

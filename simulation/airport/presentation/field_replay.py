"""Compile one Gazebo airport run into a local, network-free WebGL2 replay."""

import argparse
import base64
import gzip
import json
from pathlib import Path

import numpy as np

from ..algorithms.routing import Stand
from ..application.stand_verify import verify
from .field_scene import SHOTS, Mesh, read_mission, scenery, transforms, vertices

HERE = Path(__file__).with_name("field")


def pack(binary):
    return base64.b64encode(gzip.compress(binary, compresslevel=5, mtime=0)).decode(
        "ascii"
    )


def image_url(file):
    return "data:image/png;base64," + base64.b64encode(file.read_bytes()).decode(
        "ascii"
    )


def package(folder, detail=None):
    run = read_mission(folder)
    site = scenery(run, detail)
    shell = Mesh()
    shell.box("888888", 0, 0, 0, 1350, 1350, 1350)
    site["sky"] = vertices(shell)
    site["sky"][:, 9] = 6
    bodies = []
    matrices = []
    frames = []
    pictures = []
    for f in run["frames"]:
        row = []
        names = []
        for name, m in transforms(f, run):
            if name not in ("apron", "barrier"):
                names.append(name)
                row.append(m.T)
        if bodies and names != bodies:
            raise ValueError("Inconsistent dynamic geometry")
        bodies = names
        matrices.append(row)
        frames.append(
            {
                key: f.get(key)
                for key in (
                    "t",
                    "state",
                    "speed",
                    "phase",
                    "height",
                    "load",
                    "angle",
                    "wall",
                    "person",
                    "hold",
                    "trip",
                    "replan",
                    "slides",
                    "plan",
                    "stopped",
                )
            }
        )
        if "observer" in f:
            t, name = f["observer"]
            pictures.append([t, image_url(folder / name)])
    return {
        "shapes": {k: pack(v.astype("<f4").tobytes()) for k, v in site.items()},
        "names": bodies,
        "matrices": pack(np.array(matrices, dtype="<f4").tobytes()),
        "shots": SHOTS,
        "frames": frames,
        "photos": pictures,
        "cameras": [
            image_url(folder / name)
            for name in ("approach.png", "aligned.png", "worker.png")
        ],
        "worker": json.loads((folder / "worker.json").read_text())["hit"]["box"],
        "metrics": verify(run, Stand(**run["goal"])),
        "vert": (HERE / "scene.vert").read_text(),
        "frag": (HERE / "scene.frag").read_text(),
    }


def build(folder, output, detail=None):
    data = package(folder, detail)
    encoded = json.dumps(data, allow_nan=False, separators=(",", ":")).replace(
        "<", "\\u003c"
    )
    output.write_text((HERE / "replay.html").read_text().replace("__SIM__", encoded))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("folder", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--detail", type=Path)
    args = parser.parse_args()
    build(args.folder, args.output, args.detail)

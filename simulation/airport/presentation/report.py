"""Bundle immutable Gazebo evidence as an offline HTML report."""

from pathlib import Path
from xml.etree import ElementTree as ET
import base64
import json
import struct
from ..algorithms.planning import PARTS

HERE = Path(__file__).parent


def boxes(link):
    for vis in link.findall("visual"):
        if vis.find("geometry/box") is None:
            continue
        yield [
            list(map(float, vis.findtext(path).split()[:3]))
            for path in ("pose", "geometry/box/size", "material/diffuse")
        ]


def load_mesh(path):
    vertices = []
    normals = []
    data = bytearray()
    for line in path.read_text().splitlines():
        kind, *values = line.split()
        if kind == "v":
            vertices.append(list(map(float, values)))
        if kind == "vn":
            normals.append(list(map(float, values)))
        if kind == "f":
            for v in values:
                i, _, j = v.split("/")
                data.extend(
                    struct.pack("<6f", *vertices[int(i) - 1], *normals[int(j) - 1])
                )
    return base64.b64encode(data).decode()


def html(root, runs):
    data = dict(runs=runs, parts=PARTS, meshes={}, apron={})
    for run in runs:
        path = root / run["case"]
        sdf = ET.parse(path / "airport.sdf")
        data["apron"][run["case"]] = list(
            boxes(sdf.find(".//model[@name='apron']/link"))
        )
        if (path / "scan.json").exists():
            run["capture"] = json.loads((path / "scan.json").read_text())["stamp"]
            run["image"] = (
                "data:image/png;base64,"
                + base64.b64encode((path / "camera.png").read_bytes()).decode()
            )
        run["handling"] = {}
        for phase in ("capture", "release"):
            record = path / (phase + ".json")
            if record.exists():
                run["handling"][phase] = json.loads(record.read_text())
        if data["meshes"]:
            continue
        data["body"] = list(boxes(sdf.find(".//link[@name='tug']")))
        for vis in sdf.findall(".//link[@name='jet']/visual"):
            file = vis.findtext("geometry/mesh/uri")
            if not file:
                continue
            color = list(map(float, vis.findtext("material/diffuse").split()[:3]))
            data["meshes"][file] = [load_mesh(path / file), color]
    return (
        (HERE / "report.html")
        .read_text()
        .replace("__VIEWER__", (HERE / "viewer.js").read_text())
        .replace("__DATA__", json.dumps(data).replace("</", "<\\/"))
    )

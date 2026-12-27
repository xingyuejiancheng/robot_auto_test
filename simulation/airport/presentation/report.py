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


def attach_scan(run, path):
    scan = json.loads((path / "scan.json").read_text())
    index = next(
        (i for i, f in enumerate(run["frames"])
         if f.get("sensorTime") is not None
         and abs(f["sensorTime"] - scan["stamp"]) <= 0.015),
        None,
    )
    if index is None or not {"angleMin", "step", "ranges"} <= scan.keys():
        raise ValueError("Incomplete or unsynchronized scan")
    image = base64.b64encode((path / "camera.png").read_bytes()).decode()
    run.update(scan=scan, beams=len(scan["ranges"]), captureIndex=index,
               image="data:image/png;base64," + image)


def html(root, runs, rows=()):
    data = dict(runs=[dict(run) for run in runs], parts=PARTS, meshes={}, apron={})
    data["failures"] = [row["case"] for row in rows if row["result"] == "ERROR"]
    for run in data["runs"]:
        path = root / run["case"]
        sdf = ET.parse(path / "airport.sdf")
        data["apron"][run["case"]] = list(
            boxes(sdf.find(".//model[@name='apron']/link"))
        )
        if (path / "scan.json").exists():
            try:
                attach_scan(run, path)
            except (KeyError, TypeError, ValueError, OSError):
                run["snapshotWarning"] = True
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
        .replace("__TELEMETRY__", (HERE / "telemetry.js").read_text())
        .replace("__DATA__", json.dumps(data).replace("</", "<\\/"))
    )


def rebuild(root, output=None):
    """Re-render a local batch without changing its original evidence or verdict."""
    rows = json.loads((root / "summary.json").read_text())["results"]
    runs = []
    for row in rows:
        case = row["case"]
        if not case.isidentifier():
            raise ValueError("Invalid case directory")
        record = root / case / "run.json"
        if record.exists():
            run = json.loads(record.read_text())
            if run["case"] != case:
                raise ValueError("Case mismatch")
            runs.append(dict(run, passed=row["passed"]))
    output = output or root / "review.html"
    if output.resolve() == (root / "index.html").resolve():
        raise ValueError("Keep the original batch report")
    output.write_text(html(root, runs, rows), encoding="utf-8")
    return output


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description="Rebuild an archived airport report")
    parser.add_argument("batch", type=Path)
    parser.add_argument("--output", type=Path, help="Write outside a read-only archive")
    args = parser.parse_args()
    print(rebuild(args.batch, args.output))

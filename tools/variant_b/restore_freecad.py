"""Open an exported robot bundle in FreeCAD's Python runtime and save its CAD tree."""
import hashlib
import json
from pathlib import Path
import sys
import tempfile
import xml.etree.ElementTree as ET
from zipfile import ZipFile

import FreeCAD as App
import Part


def matrix(rows):
    return App.Matrix(*(value for row in (*rows, (0, 0, 0, 1)) for value in row))


def restore(bundle, destination):
    destination = Path(destination).resolve()
    if destination.exists():
        raise FileExistsError(destination)
    with tempfile.TemporaryDirectory(dir=destination.parent) as directory:
        staging = Path(directory) / "model"
        staging.mkdir()
        restore_directory(bundle, staging, destination)
        staging.rename(destination)


def restore_directory(bundle, staging, destination):
    document = App.newDocument("RobotAssembly")
    try:
        with ZipFile(bundle) as archive, tempfile.TemporaryDirectory() as directory:
            manifest = json.loads(archive.read("model.json"))
            if manifest["schema_version"] != 1:
                raise ValueError("Unbekannte Modellpaketversion.")
            original = archive.read("source.step")
            if hashlib.sha256(original).hexdigest() != manifest["source_sha256"]:
                raise ValueError("STEP-Prüfsumme stimmt nicht.")
            (staging / "source.step").write_bytes(original)
            (staging / "model.json").write_bytes(archive.read("model.json"))
            nodes, placements, shapes = {}, {}, {}
            for key, row in manifest["occurrences"].items():
                parent, definition = row["parent"], row["definition"]
                assembly = definition is None
                if assembly:
                    obj = document.addObject("App::Part", "Assembly")
                else:
                    if not isinstance(definition, int):
                        raise ValueError("Ungültige CAD-Definition.")
                    if definition not in shapes:
                        shape_path = Path(directory) / f"{definition}.brep"
                        shape_path.write_bytes(archive.read(f"cad/{definition}.brep"))
                        shapes[definition] = Part.read(str(shape_path))
                        if shapes[definition].isNull():
                            raise ValueError(f"Leerer CAD-Körper {definition}.")
                    obj = document.addObject("Part::Feature", "Component")
                    obj.Shape = shapes[definition].copy()
                    obj.addProperty("App::PropertyString", "RigidBody", "Import")
                    obj.RigidBody = manifest["owners"][key]
                obj.Label = row["name"]
                obj.addProperty("App::PropertyString", "SourceLabel", "Import")
                obj.SourceLabel = row["name"]
                obj.addProperty("App::PropertyString", "OccurrenceID", "Import")
                obj.OccurrenceID = key
                obj.addProperty("App::PropertyString", "InstanceName", "Import")
                obj.InstanceName = row["instance_name"]
                absolute = App.Placement(matrix(row["placement_mm"]))
                if parent is not None:
                    nodes[parent].addObject(obj)
                relative = placements[parent].inverse().multiply(absolute) if parent else absolute
                obj.Placement = (relative if assembly else
                                 relative.multiply(shapes[definition].Placement))
                nodes[key], placements[key] = obj, absolute

            (staging / "meshes").mkdir()
            robot = ET.fromstring(archive.read("robot.urdf"))
            expected = {f"meshes/{key}.stl" for key in manifest["bodies"]
                        if key == "base" or (key.startswith("body_") and key[5:].isdigit())}
            if len(expected) != len(manifest["bodies"]):
                raise ValueError("Ungültige Körper-ID im Modellpaket.")
            for element in robot.findall(".//mesh"):
                filename = element.get("filename")
                if filename not in expected:
                    raise ValueError("Ungültiger Meshpfad im Modellpaket.")
                path = staging / filename
                if not path.exists():
                    path.write_bytes(archive.read(filename))
                element.set("filename", (destination / filename).as_uri())
            ET.ElementTree(robot).write(staging / "robot.urdf", encoding="utf-8",
                                        xml_declaration=True)
            (staging / "robot.srdf").write_bytes(archive.read("robot.srdf"))
            document.recompute()
            document.saveAs(str(staging / "robot.FCStd"))
        print(f"{len(nodes)} CAD-Knoten · {len(manifest['owners'])} Bauteilvorkommen")
    finally:
        App.closeDocument(document.Name)


if __name__ == "__main__":
    restore(*sys.argv[1:])

"""Install portable model data and resolve named, immutable revisions."""
from contextlib import contextmanager
import fcntl
import hashlib
from importlib.metadata import entry_points
import json
import math
import os
from pathlib import Path
import re
import shutil
import struct
import tempfile
import unicodedata
import xml.etree.ElementTree as ET
from zipfile import ZipFile


STEM = re.compile(r"[a-z][a-z0-9_]{0,62}")
IDENTIFIER = re.compile(r"[a-zA-Z][a-zA-Z0-9_]*")
REVISION = re.compile(r"[a-f0-9]{64}")
MAX_BUNDLE = 1024**3


def model_name(label):
    ascii_label = unicodedata.normalize("NFKD", label.strip().lower()).encode("ascii", "ignore").decode()
    ascii_label = re.sub(r"\.(step|stp)$", "", ascii_label)
    stem = re.sub(r"[^a-z0-9]+", "_", ascii_label).strip("_")
    stem = stem if stem and stem[0].isalpha() else "modell_" + stem
    return stem[:63].rstrip("_")


def data_root():
    return Path(os.environ.get("XDG_DATA_HOME") or Path.home() / ".local/share") / "RoboterImport"


@contextmanager
def lock(path, *, blocking=True):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("a") as stream:
        fcntl.flock(stream, fcntl.LOCK_EX | (0 if blocking else fcntl.LOCK_NB))
        yield


def atomic_text(path, contents):
    with tempfile.TemporaryDirectory(dir=path.parent) as temp:
        candidate = Path(temp) / path.name
        candidate.write_text(contents, encoding="utf-8")
        candidate.replace(path)


def bundle_revision(path):
    """Fingerprint model contents independently of ZIP timestamps and compression."""
    digest = hashlib.sha256()
    with ZipFile(path) as archive:
        entries = archive.infolist()
        names = {entry.filename for entry in entries}
        if (len(names) != len(entries) or len(names) > 10000
                or sum(entry.file_size for entry in entries) > MAX_BUNDLE
                or any(not re.fullmatch(r"[a-zA-Z0-9_./]+", name)
                       or any(part in {"", ".", ".."} for part in name.split("/")) for name in names)):
            raise ValueError("Modellpaket enthält unerwartete oder zu große Einträge.")
        for name in sorted(names):
            with archive.open(name) as stream:
                digest.update(name.encode("ascii") + b"\0")
                digest.update(hashlib.file_digest(stream, "sha256").digest())
    return digest.hexdigest()


def number_list(text, size):
    values = tuple(map(float, text.split()))
    if len(values) != size or any(not math.isfinite(value) for value in values):
        raise ValueError("Ungültiger URDF-Zahlenvektor.")
    return values


def required(element, tag, attributes, children=()):
    if (element is None or element.tag != tag or set(element.attrib) != set(attributes)
            or sorted(child.tag for child in element) != sorted(children)):
        raise ValueError(f"Unerwartete Elemente oder Attribute bei {tag}.")
    return element


def read_xml(archive, name):
    payload = archive.read(name)
    if b"<!" in payload or len(payload) > 4 * 1024**2:
        raise ValueError(f"Ungültige XML-Beschreibung: {name}")
    return ET.fromstring(payload)


def descriptions(archive, manifest, package):
    bodies, owned, joints = (manifest[key] for key in ("bodies", "owners", "joints"))
    virtual = manifest.get("virtual_bodies", [])
    if not isinstance(virtual, list) or any(not isinstance(body, str) for body in virtual):
        raise ValueError("Ungültige Liste virtueller Zwischenglieder.")
    virtual_bodies = set(virtual)
    occurrences = {name for name, row in manifest["occurrences"].items()
                   if row["definition"] is not None}
    if ("base" not in bodies or set(owned) != occurrences
            or set(owned.values()) != set(bodies) - virtual_bodies
            or set(joints) != set(bodies) - {"base"}
            or len(virtual_bodies) != len(virtual)
            or not virtual_bodies <= set(joints) & {joint["parent"] for joint in joints.values()}
            or any(not IDENTIFIER.fullmatch(body) for body in bodies)):
        raise ValueError("Die CAD-Zuordnung oder Körperliste ist ungültig.")
    robot = read_xml(archive, "robot.urdf")
    required(robot, "robot", ["name"], ["link"] * len(bodies) + ["joint"] * len(joints))
    if {link.get("name") for link in robot.findall("link")} != set(bodies):
        raise ValueError("URDF-Körper stimmen nicht mit der CAD-Zuordnung überein.")
    for link in robot.findall("link"):
        if link.get("name") in virtual_bodies:
            required(link, "link", ["name"])
            continue
        required(link, "link", ["name"], ["visual", "collision"])
        mesh_path = f"meshes/{link.get('name')}.stl"
        for kind in ("visual", "collision"):
            geometry = required(link.find(kind), kind, [], ["geometry"])[0]
            mesh = required(geometry, "geometry", [], ["mesh"])[0]
            required(mesh, "mesh", ["filename"])
            if mesh.get("filename") != mesh_path:
                raise ValueError(f"Unerwarteter Mesh-Pfad: {mesh.get('filename')}")
            mesh.set("filename", f"package://{package}/{mesh_path}")

    movable = set()
    edges = {}
    if {joint.get("name") for joint in robot.findall("joint")} != {f"joint_{key}" for key in joints}:
        raise ValueError("Gelenknamen stimmen nicht mit dem Manifest überein.")
    for item in robot.findall("joint"):
        name, kind = item.get("name"), item.get("type")
        key = name.removeprefix("joint_")
        entry = joints[key]
        if kind not in {"fixed", "revolute", "prismatic"} or entry["kind"] != kind:
            raise ValueError(f"Ungültige Gelenkart bei {name}.")
        fields = ["parent", "child", "origin"] + ([] if kind == "fixed" else ["axis", "limit"])
        required(item, "joint", ["name", "type"], fields)
        parent = required(item.find("parent"), "parent", ["link"]).get("link")
        child = required(item.find("child"), "child", ["link"]).get("link")
        if parent not in bodies or child != key or child != entry["child"] or parent != entry["parent"]:
            raise ValueError(f"Ungültige Körperverbindung bei {name}.")
        edges[child] = parent
        origin = required(item.find("origin"), "origin", ["xyz", "rpy"])
        xyz = number_list(origin.get("xyz"), 3)
        rpy = number_list(origin.get("rpy"), 3)
        parent_pivot = joints[parent]["pivot_mm"] if parent != "base" else (0, 0, 0)
        expected = tuple((x - y) / 1000 for x, y in zip(entry["pivot_mm"], parent_pivot, strict=True))
        if any(rpy) or not all(math.isclose(x, y, abs_tol=1e-10) for x, y in zip(xyz, expected, strict=True)):
            raise ValueError(f"Gelenkursprung stimmt nicht mit dem Modell überein: {name}")
        if kind != "fixed":
            axis = number_list(required(item.find("axis"), "axis", ["xyz"]).get("xyz"), 3)
            limit = required(item.find("limit"), "limit", ["lower", "upper", "velocity", "effort"])
            lower, upper, speed, effort = (float(limit.get(field)) for field in
                                          ("lower", "upper", "velocity", "effort"))
            factor = .001 if kind == "prismatic" else 1
            if (not math.isclose(math.hypot(*axis), 1, abs_tol=1e-9)
                    or not all(math.isclose(x, y, abs_tol=1e-10) for x, y in
                               zip(axis, entry["axis"], strict=True))
                    or not all(math.isfinite(x) for x in (lower, upper, speed, effort))
                    or not lower <= 0 <= upper or lower >= upper or speed <= 0 or effort < 0
                    or any(not math.isclose(value, entry[field] * factor, abs_tol=1e-12)
                           for value, field in zip((lower, upper, speed), ("lower", "upper", "speed")))):
                raise ValueError(f"Ungültige Achse oder Grenzen bei {name}.")
            movable.add(name)
    reached = {"base"}
    remaining = set(edges)
    while remaining:
        attached = {child for child in remaining if edges[child] in reached}
        if not attached:
            raise ValueError("Die Gelenke müssen einen zusammenhängenden Baum bilden.")
        remaining -= attached
        reached |= attached

    srdf = read_xml(archive, "robot.srdf")
    exceptions = [tuple(pair) for pair in manifest.get("collision_exceptions", [])]
    allowed_pairs = set()
    for child, parent in edges.items():
        if child in virtual_bodies or f"joint_{child}" not in movable:
            continue
        while parent in virtual_bodies:
            parent = edges[parent]
        allowed_pairs.add((parent, child))
    if set(exceptions) - allowed_pairs or len(set(exceptions)) != len(exceptions):
        raise ValueError("Ungültige Lager-Ausnahme im Modellmanifest.")
    semantic_tags = (["group"] if movable else []) + ["disable_collisions"] * len(exceptions)
    required(srdf, "robot", ["name"], semantic_tags)
    actual_pairs = set()
    for entry in srdf.findall("disable_collisions"):
        required(entry, "disable_collisions", ["link1", "link2", "reason"])
        if entry.get("reason") != "User":
            raise ValueError("Unbestätigte Lager-Ausnahme in der SRDF.")
        actual_pairs.add((entry.get("link1"), entry.get("link2")))
    if actual_pairs != set(exceptions):
        raise ValueError("Lager-Ausnahmen stimmen nicht mit dem Manifest überein.")
    if srdf.get("name") != robot.get("name"):
        raise ValueError("URDF- und SRDF-Roboternamen stimmen nicht überein.")
    if movable:
        group = required(srdf.find("group"), "group", ["name"], ["joint"] * len(movable))
        if group.get("name") != "robot" or {
            required(joint, "joint", ["name"]).get("name") for joint in group
        } != movable:
            raise ValueError("SRDF-Planungsgruppe stimmt nicht mit der Kette überein.")
    return robot, srdf


def install(bundle, root):
    if bundle.stat().st_size > MAX_BUNDLE:
        raise ValueError("Modellpaket überschreitet das Größenlimit.")
    revisions = root / "revisions"
    revisions.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=revisions) as directory:
        candidate = Path(directory) / "revision"
        candidate.mkdir()
        copy = candidate / "model.zip"
        shutil.copyfile(bundle, copy)
        revision = bundle_revision(copy)
        target = revisions / revision
        if target.is_dir():
            return target
        _unpack(copy, candidate, revision)
        candidate.replace(target)
    return target


def shaded_mesh(source, target, header, body):
    """Provide STL face normals for RViz while preserving every triangle vertex."""
    target.write(header)
    for block in iter(lambda: source.read(50 * 4096), b""):
        shaded = bytearray(block)
        for offset in range(0, len(block), 50):
            xyz = struct.unpack_from("<9f", block, offset + 12)
            if not all(map(math.isfinite, xyz)):
                raise ValueError(f"Nicht endliche Punktkoordinate im STL für {body}.")
            a, b, c = xyz[:3]
            x, y, z = (xyz[3]-a, xyz[4]-b, xyz[5]-c)
            u, v, w = (xyz[6]-a, xyz[7]-b, xyz[8]-c)
            normal = (y*w-z*v, z*u-x*w, x*v-y*u)
            length = math.hypot(*normal)
            if length:
                struct.pack_into("<3f", shaded, offset, *(value/length for value in normal))
        target.write(shaded)


def _unpack(copy, candidate, revision):
    package = f"kursmodell_{revision}"
    prefix = candidate / "prefix"
    share = prefix / "share" / package
    meshes = share / "meshes"
    meshes.mkdir(parents=True)
    marker = prefix / "share/ament_index/resource_index/packages" / package
    marker.parent.mkdir(parents=True)
    marker.touch()
    with ZipFile(copy) as archive:
        names = set(archive.namelist())
        if archive.getinfo("model.json").file_size > 16 * 1024**2:
            raise ValueError("Modellmanifest ist zu groß.")
        manifest = json.loads(archive.read("model.json"))
        if (manifest["schema_version"] != 1
                or manifest["units"] != {"cad": "mm", "revolute": "rad", "prismatic": "mm"}):
            raise ValueError("Nicht unterstützte Modellversion oder Einheit.")
        robot, semantic = descriptions(archive, manifest, package)
        mesh_bodies = set(manifest["bodies"]) - set(manifest.get("virtual_bodies", []))
        expected = {"model.json", "source.step", "robot.urdf", "robot.srdf"}
        expected |= {f"meshes/{body}.stl" for body in mesh_bodies}
        expected |= {f"cad/{row['definition']}.brep" for row in manifest["occurrences"].values()
                     if row["definition"] is not None}
        if names != expected:
            raise ValueError("Modellpaket enthält fehlende oder unerwartete Ressourcen.")
        with archive.open("source.step") as source:
            if hashlib.file_digest(source, "sha256").hexdigest() != manifest["source_sha256"]:
                raise ValueError("STEP-Prüfsumme stimmt nicht mit dem Manifest überein.")
        for body in sorted(mesh_bodies):
            name = f"{body}.stl"
            with archive.open(f"meshes/{name}") as source:
                header = source.read(84)
                triangles = struct.unpack_from("<I", header, 80)[0] if len(header) == 84 else 0
                if not triangles or archive.getinfo(f"meshes/{name}").file_size != 84 + 50 * triangles:
                    raise ValueError(f"Ungültiges STL für {body}.")
                with (meshes / name).open("wb") as target:
                    shaded_mesh(source, target, header, body)
    for name, document in (("robot.urdf", robot), ("robot.srdf", semantic)):
        ET.ElementTree(document).write(candidate / name, encoding="utf-8", xml_declaration=True)
    (candidate / "model.json").write_text(json.dumps(manifest), encoding="utf-8")


def model_entry(root, stem):
    if not STEM.fullmatch(stem):
        raise ValueError("Ungültiger ROS-Modellname.")
    return root / "commands" / f"robot_import_{stem}-1.0.dist-info"


def resolve(root, stem):
    entry = model_entry(root, stem)
    revision = (entry / "revision").read_text().strip()
    if not REVISION.fullmatch(revision):
        raise ValueError("Ungültige Registrierung.")
    return root / "revisions" / revision


def activate(root, stem, revision):
    entry = model_entry(root, stem)
    if entry.exists():
        atomic_text(entry / "revision", revision.name + "\n")
        return
    entry.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=entry.parent) as directory:
        candidate = Path(directory) / entry.name
        candidate.mkdir()
        (candidate / "METADATA").write_text(
            f"Metadata-Version: 2.1\nName: robot-import-{stem}\nVersion: 1.0\n")
        (candidate / "entry_points.txt").write_text(
            f"[ros2cli.command]\n{stem}.step = robot_import_bringup.model_command:ModelCommand\n")
        (candidate / "revision").write_text(revision.name + "\n")
        (candidate / "source_sha256").write_text(
            json.loads((revision / "model.json").read_text())["source_sha256"])
        candidate.replace(entry)


def available_name(root, label, revision, update=False):
    first = model_name(label)
    other_verbs = {item.name for item in entry_points(group="ros2cli.command")
                   if item.value != "robot_import_bringup.model_command:ModelCommand"}
    source = json.loads((revision / "model.json").read_text())["source_sha256"]
    for index in range(1, 10000):
        suffix = "" if index == 1 else f"_{index}"
        stem = first[:63 - len(suffix)] + suffix
        entry = model_entry(root, stem)
        if f"{stem}.step" in other_verbs:
            continue
        if not entry.exists() or resolve(root, stem) == revision:
            return stem
        if index == 1 and update and (entry / "source_sha256").read_text() == source:
            return stem
    raise ValueError("Kein freier ROS-Modellname.")

"""Rigid ownership, CAD-zero forward kinematics and portable model ZIP export."""
from dataclasses import asdict, dataclass
import io
import json
import math
from pathlib import Path
import struct
import tempfile
import xml.etree.ElementTree as ET
import zipfile

from cad import transform


@dataclass(frozen=True)
class Joint:
    parent: str
    child: str
    kind: str
    pivot_mm: tuple
    axis: tuple
    lower: float = 0
    upper: float = 0
    speed: float = 0
    source: str = "Benutzereingabe"


def normalize(vector):
    length = math.hypot(*vector)
    if not math.isfinite(length) or length < 1e-9:
        raise ValueError("Die Achsrichtung muss von Null verschieden sein.")
    return tuple(x / length for x in vector)


def validate(bodies, owners, leaves, joints, virtual_bodies=()):
    virtual_bodies = set(virtual_bodies)
    if (set(owners) != set(leaves) or set(owners.values()) != set(bodies) - virtual_bodies
            or not virtual_bodies <= set(joints) & {joint.parent for joint in joints.values()}):
        raise ValueError("Die CAD-Zuordnung oder die virtuellen Zwischenglieder sind ungültig.")
    if set(joints) != set(bodies) - {"base"}:
        raise ValueError("Jeder Körper außer der Basis braucht genau eine Verbindung.")
    for child, joint in joints.items():
        if joint.parent not in bodies or joint.child != child:
            raise ValueError("Die Gelenkverbindung verweist auf einen unbekannten Körper.")
        if joint.kind not in {"fixed", "revolute", "prismatic"}:
            raise ValueError("Unbekannte Gelenkart.")
        finite = all(math.isfinite(v) for v in (*joint.pivot_mm, *joint.axis,
                                               joint.lower, joint.upper, joint.speed))
        if not finite or not math.isclose(math.hypot(*joint.axis), 1, abs_tol=1e-8):
            raise ValueError("Gelenkdaten müssen endlich sein und eine normierte Achse haben.")
        if joint.kind != "fixed" and not (
                joint.lower <= 0 <= joint.upper and joint.lower < joint.upper and joint.speed > 0):
            raise ValueError("Grenzen müssen die CAD-Nullstellung einschließen. Tempo muss positiv sein.")
        visited = {child}
        parent = joint.parent
        while parent != "base":
            if parent in visited:
                raise ValueError("Geschlossene Ketten werden in diesem Assistenten nicht exportiert.")
            visited.add(parent)
            parent = joints[parent].parent


def motion(joint, q, point):
    if joint.kind == "fixed" or q == 0:
        return point
    if joint.kind == "prismatic":
        return tuple(p + q * a for p, a in zip(point, joint.axis))
    u, v, w = joint.axis
    x, y, z = (p - c for p, c in zip(point, joint.pivot_mm))
    dot = u*x + v*y + w*z
    cross = (v*z - w*y, w*x - u*z, u*y - v*x)
    co, si = math.cos(q), math.sin(q)
    return tuple(c + co*p + si*k + (1-co)*dot*a for c, p, k, a
                 in zip(joint.pivot_mm, (x, y, z), cross, joint.axis))


def pose_point(body, joints, values, point):
    for _ in range(len(joints)):
        joint = joints.get(body)
        if joint is None:
            break
        point = motion(joint, values.get(body, 0), point)
        body = joint.parent
    return point


def leaves(cad):
    return {key for key, row in cad.occurrences.items() if row["definition"] is not None}


def vector(values):
    return " ".join(f"{value:.12g}" for value in values)


def descriptions(bodies, joints, virtual_bodies=()):
    robot = ET.Element("robot", name="importierter_roboter")
    semantic = ET.Element("robot", name=robot.get("name"))
    group = ET.SubElement(semantic, "group", name="robot")
    pivot = {"base": (0, 0, 0), **{key: j.pivot_mm for key, j in joints.items()}}
    for body in bodies:
        link = ET.SubElement(robot, "link", name=body)
        if body in virtual_bodies:
            continue
        for kind in ("visual", "collision"):
            geom = ET.SubElement(ET.SubElement(link, kind), "geometry")
            ET.SubElement(geom, "mesh", filename=f"meshes/{body}.stl")
    for body, joint in joints.items():
        name = f"joint_{body}"
        item = ET.SubElement(robot, "joint", name=name, type=joint.kind)
        ET.SubElement(item, "parent", link=joint.parent)
        ET.SubElement(item, "child", link=joint.child)
        offset = ((x-y)*.001 for x, y in zip(pivot[body], pivot[joint.parent]))
        ET.SubElement(item, "origin", xyz=vector(offset), rpy="0 0 0")
        if joint.kind != "fixed":
            factor = .001 if joint.kind == "prismatic" else 1
            ET.SubElement(item, "axis", xyz=vector(joint.axis))
            ET.SubElement(item, "limit", lower=str(joint.lower*factor),
                          upper=str(joint.upper*factor), velocity=str(joint.speed*factor),
                          effort="0")
            ET.SubElement(group, "joint", name=name)
    if not len(group):
        semantic.remove(group)
    return robot, semantic, pivot


def stl(cad, occurrences, pivot):
    output = io.BytesIO()
    output.write(bytes(80))
    output.write(bytes(4))
    count = 0
    for identifier in occurrences:
        row = cad.occurrences[identifier]
        for face in cad.definitions[row["definition"]]:
            vertices = [tuple((x-y)*.001 for x, y in zip(
                transform(row["placement_mm"], p), pivot)) for p in face.vertices]
            for i, j, k in face.triangles:
                output.write(struct.pack("<12fH", 0, 0, 0, *vertices[i], *vertices[j],
                                         *vertices[k], 0))
                count += 1
    output.seek(80)
    output.write(struct.pack("<I", count))
    return output.getvalue()


def bearing_pairs(joints, virtual_bodies):
    pairs = []
    for joint in joints.values():
        if joint.kind == "fixed" or joint.child in virtual_bodies:
            continue
        parent = joint.parent
        while parent in virtual_bodies:
            parent = joints[parent].parent
        pairs.append((parent, joint.child))
    return pairs


def export_bundle(path, cad, bodies, owners, joints, collision_exceptions=(), *, virtual_bodies=()):
    from OCP.BRepTools import BRepTools
    from OCP.TopTools import TopTools_FormatVersion

    virtual_bodies = set(virtual_bodies)
    validate(bodies, owners, leaves(cad), joints, virtual_bodies)
    incomplete = {key for key, areas in cad.unmeshed.items()
                  if any(not math.isfinite(area) or abs(area) > 1e-6 for area in areas)}
    if incomplete:
        affected = [f"{row['name']} ({key})" for key, row in cad.occurrences.items()
                    if row["definition"] in incomplete]
        preview = ", ".join(affected[:4])
        if len(affected) > 4:
            preview += f" und {len(affected) - 4} weitere"
        raise ValueError(f"CAD-Fläche ohne Netz bei {preview}. Bitte im CAD prüfen "
                         "und STEP erneut exportieren.")
    robot, semantic, pivot = descriptions(bodies, joints, virtual_bodies)
    pairs = sorted(set(tuple(pair) for pair in collision_exceptions))
    if not set(pairs) <= set(bearing_pairs(joints, virtual_bodies)):
        raise ValueError("Für Kollisionen dürfen nur bestätigte Lagerpaare ausgenommen werden.")
    for parent, child in pairs:
        ET.SubElement(semantic, "disable_collisions", link1=parent, link2=child, reason="User")
    manifest = dict(schema_version=1, source_sha256=cad.sha256,
                    units=dict(cad="mm", revolute="rad", prismatic="mm"),
                    reference="STEP export pose = q=0; operator-confirmed simulation ranges",
                    bodies=bodies, owners=owners, occurrences=cad.occurrences,
                    near_zero_area_faces_mm2=cad.unmeshed,
                    joints={key: asdict(value) for key, value in joints.items()},
                    collision_policy=("operator-confirmed bearing pairs excluded in simulation" if pairs
                                      else "all link pairs remain enabled; no physical validation"))
    if pairs:
        manifest["collision_exceptions"] = pairs
    if virtual_bodies:
        manifest["virtual_bodies"] = sorted(virtual_bodies)
    target = Path(path)
    with tempfile.TemporaryDirectory(dir=target.parent) as temporary:
        temp = Path(temporary)
        archive_path = temp / "model.zip"
        with zipfile.ZipFile(archive_path, "w", zipfile.ZIP_DEFLATED) as archive:
            archive.writestr("source.step", cad.source)
            archive.writestr("model.json", json.dumps(manifest, ensure_ascii=False, indent=2))
            for key, shape in cad.shapes.items():
                filename = temp / f"{key}.brep"
                if not BRepTools.Write_s(shape, str(filename), False, False,
                                         TopTools_FormatVersion.TopTools_FormatVersion_VERSION_1):
                    raise ValueError(f"CAD-Definition {key} konnte nicht gespeichert werden.")
                archive.write(filename, f"cad/{filename.name}")
            for filename, document in (("robot.urdf", robot), ("robot.srdf", semantic)):
                ET.indent(document)
                archive.writestr(filename, ET.tostring(document, encoding="utf-8",
                                                     xml_declaration=True))
            for body in bodies:
                if body in virtual_bodies:
                    continue
                parts = [key for key, owner in owners.items() if owner == body]
                archive.writestr(f"meshes/{body}.stl", stl(cad, parts, pivot[body]))
        archive_path.replace(target)

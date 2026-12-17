"""Guided joint proposals and persistence for identical STEP occurrences."""
from dataclasses import asdict, dataclass
import json
import math
import os
from pathlib import Path
import tempfile

from cad import transform
from model import Joint, leaves, normalize, validate


def axis_values(row, face):
    pivot, direction, _ = face.axis
    return (transform(row["placement_mm"], pivot),
            normalize(transform(row["placement_mm"], direction, False)))


def axial_interval(points, pivot, axis):
    values = [sum((v - p) * a for v, p, a in zip(point, pivot, axis)) for point in points]
    return min(values), max(values)


def line_distance(point, origin, axis):
    delta = tuple(a - b for a, b in zip(point, origin))
    length = sum(a * b for a, b in zip(delta, axis))
    return math.hypot(*(v - length * a for v, a in zip(delta, axis)))


def cylinders(model, occurrences):
    for key in occurrences:
        row = model.occurrences[key]
        for face in model.definitions[row["definition"]]:
            if face.axis:
                yield key, axis_values(row, face), face.axis[2], row, face


@dataclass(frozen=True)
class CylinderMatch:
    parent_key: str
    child_key: str
    parent_axis: tuple
    child_axis: tuple
    parent_radius: float
    child_radius: float
    alignment: float
    offset: float
    parent_interval: tuple
    child_interval: tuple
    overlap: float
    tolerance: float
    relaxed: bool


def cylinder_matches(model, parent, child, relaxed=False):
    parent_faces = list(cylinders(model, parent))
    child_faces = list(cylinders(model, child))
    if not parent_faces or len(parent_faces) * len(child_faces) > 250_000:
        return
    parent_extents = {}
    for key, (pivot, axis), radius, row, face in child_faces:
        child_interval = None
        for index, (parent_key, (other, direction), other_radius, parent_row, parent_face) in enumerate(parent_faces):
            tolerance = .08 if relaxed else max(.05, min(.5, .025 * radius))
            alignment = abs(sum(a*b for a, b in zip(axis, direction)))
            if alignment < .9999 or (not relaxed and abs(radius - other_radius) > tolerance):
                continue
            offset = line_distance(other, pivot, axis)
            if offset > tolerance:
                continue
            if child_interval is None:
                child_interval = axial_interval(
                    (transform(row["placement_mm"], p) for p in face.vertices), pivot, axis)
            if index not in parent_extents:
                parent_extents[index] = tuple(transform(parent_row["placement_mm"], p)
                                              for p in parent_face.vertices)
            other_interval = axial_interval(parent_extents[index], pivot, axis)
            overlap = min(child_interval[1], other_interval[1]) - max(child_interval[0], other_interval[0])
            if overlap <= (-.75 if relaxed else 0):
                continue
            yield CylinderMatch(parent_key, key, (other, direction), (pivot, axis),
                                other_radius, radius, alignment, offset, other_interval,
                                child_interval, overlap, tolerance, relaxed)


def cylinder_pairs(model, parent, child, relaxed=False):
    for match in cylinder_matches(model, parent, child, relaxed):
        yield match.child_key, match.child_axis, min(match.parent_radius, match.child_radius)


def explain_axis(model, parent, child, source_key, values):
    """Find the same accepted CAD pair used to explain a proposed/confirmed axis."""
    for relaxed in (False, True):
        hits = (match for match in cylinder_matches(model, parent, child, relaxed)
                if source_key in {match.parent_key, match.child_key}
                and same_axis(match.child_axis, values))
        if not relaxed:
            match = next(hits, None)
        else:
            match = max(hits, key=lambda item: min(item.parent_radius, item.child_radius),
                        default=None)
        if match:
            return match
    return None


def same_axis(first, second):
    pivot, axis = first
    other, direction = second
    return (line_distance(pivot, other, direction) < .05
            and abs(sum(a*b for a, b in zip(axis, direction))) > .9999)


def suggest_axis(model, parent, child):
    """Only propose a unique line backed by a near-fitting coaxial cylinder pair."""
    candidates = []
    for key, values, _ in cylinder_pairs(model, parent, child):
        if candidates and not same_axis(candidates[0][1], values):
            return None
        if not candidates:
            candidates.append((key, values))
    return candidates[0] if candidates else None


def axis_options(model, parent, child):
    """Offer shared axes of stepped surfaces for explicit confirmation."""
    ranked = sorted(cylinder_pairs(model, parent, child, relaxed=True),
                    key=lambda option: option[2], reverse=True)
    options = []
    for key, values, radius in ranked:
        if not any(same_axis(values, previous) for _, previous, _ in options):
            options.append((key, values, radius))
            if len(options) == 12:
                break
    return options


def check_study_axis(model, parent, child, point, direction):
    """Compare unoriented lines. None means CAD offers no reference pair."""
    matches = cylinder_matches(model, parent, child, relaxed=True)
    verdict = None
    for match in matches:
        origin, axis = match.child_axis
        alignment = abs(sum(a*b for a, b in zip(axis, direction)))
        if alignment >= math.cos(math.radians(2)) and line_distance(point, origin, axis) <= .5:
            return True
        verdict = False
    return verdict


def project_directory():
    if os.name == "nt":
        home = Path(os.environ.get("LOCALAPPDATA") or Path.home() / "AppData" / "Local")
    else:
        home = Path(os.environ.get("XDG_DATA_HOME") or Path.home() / ".local" / "share")
    return home / "RoboterImport" / "Gelenkketten"


def validate_chain(cad, bodies, owners, joints, base_parts):
    if not isinstance(bodies, dict) or "base" not in bodies:
        raise ValueError("Sockel fehlt in der gespeicherten Gelenkkette.")
    if any(not isinstance(name, str) or not name or (
            key != "base" and (not key.startswith("body_") or not key[5:].isdigit()))
           for key, name in bodies.items()):
        raise ValueError("Ungültiger Körper in der gespeicherten Gelenkkette.")
    if not base_parts <= {key for key, owner in owners.items() if owner == "base"}:
        raise ValueError("Gespeicherte Sockelauswahl passt nicht zur Zuordnung.")
    # While editing, disconnected bodies may exist. Materialize temporary fixed
    # edges for validation only, never as saved joints or inferred motion.
    incomplete = set(bodies) - {"base"} - set(joints)
    checked = joints | {key: Joint("base", key, "fixed", (0, 0, 0), (0, 0, 1))
                        for key in incomplete}
    validate(bodies, owners, leaves(cad), checked)


def save_chain(directory, cad, bodies, owners, joints, base_parts, last, *, virtual_bodies=()):
    validate_chain(cad, bodies, owners, joints, base_parts)
    directory.mkdir(parents=True, exist_ok=True)
    destination = directory / f"{cad.sha256}.json"
    data = {
        "version": 1,
        "source_sha256": cad.sha256,
        "occurrences": cad.occurrences,
        "bodies": bodies,
        "owners": owners,
        "joints": [asdict(joint) for joint in joints.values()],
        "base_parts": sorted(base_parts),
        "last": last,
    }
    if virtual_bodies:
        data["virtual_bodies"] = sorted(virtual_bodies)
    with tempfile.TemporaryDirectory(dir=directory) as directory:
        draft = Path(directory) / destination.name
        draft.write_text(json.dumps(data, ensure_ascii=False, allow_nan=False), encoding="utf-8")
        draft.replace(destination)


def load_chain(directory, cad):
    filename = directory / f"{cad.sha256}.json"
    if not filename.is_file():
        return None
    data = json.loads(filename.read_text(encoding="utf-8"))
    if (data["version"] != 1 or data["source_sha256"] != cad.sha256
            or data["occurrences"] != cad.occurrences):
        raise ValueError("Die gespeicherte Gelenkkette passt nicht zu diesem STEP-Import.")
    bodies, owners = data["bodies"], data["owners"]
    joints = {}
    for entry in data["joints"]:
        entry["pivot_mm"] = tuple(entry["pivot_mm"])
        entry["axis"] = tuple(entry["axis"])
        joint = Joint(**entry)
        if joint.child in joints or len(joint.axis) != 3 or len(joint.pivot_mm) != 3:
            raise ValueError("Ungültiges Gelenk in der gespeicherten Kette.")
        joints[joint.child] = joint
    base_parts = set(data["base_parts"])
    validate_chain(cad, bodies, owners, joints, base_parts)
    virtual_bodies = set(data.get("virtual_bodies", []))
    if not virtual_bodies <= set(joints):
        raise ValueError("Ein virtueller Körper braucht ein gespeichertes Gelenk.")
    last = data["last"] if data["last"] in {"base", *joints} else "base"
    return bodies, owners, joints, base_parts, last, virtual_bodies


def clear_chain(directory, cad):
    (directory / f"{cad.sha256}.json").unlink(missing_ok=True)

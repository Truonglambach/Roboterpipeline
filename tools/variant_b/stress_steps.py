"""Test 100 STEP models and ten damaged inputs in one German Markdown report."""

import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
import struct
import subprocess
import tempfile
import time
from zipfile import ZipFile

from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPCAFControl import STEPCAFControl_Writer
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDocStd import TDocStd_Document
from OCP.TopLoc import TopLoc_Location
from OCP.XCAFDoc import XCAFDoc_DocumentTool
from OCP.gp import gp_Ax1, gp_Dir, gp_Pnt, gp_Trsf, gp_Vec

from cad import read_step
from model import Joint, export_bundle, pose_point


ROS_CHECK = (Path(__file__).resolve().parents[2] /
             "ros2_ws/src/robot_import_bringup/test/check_ros_exports.py")
SIMULATION_CASES = {1, 2, 30, 31}
MODEL_COUNT = 100
NEGATIVE_COUNT = 10
SKIPPED = "Nicht vorgesehen"


def require(condition, message):
    if not condition:
        raise ValueError(message)


def design(number):
    if number <= 20:
        return "Referenz", 1, 0, number % 4
    if number <= 50:
        return "Baugruppenstruktur", 2 + number % 5, 1 + number % 4, number % 9
    if number <= 75:
        return "Geometrische Grenzfälle", 2 + number % 4, number % 3, 5 + number % 8
    return "Lastfälle", 3 + number % 6, 2 + number % 4, (number - 75) * 22


def generate(path, number, links, depth, extra):
    document = TDocStd_Document(TCollection_ExtendedString("BinXCAF"))
    tool = XCAFDoc_DocumentTool.ShapeTool_s(document.Main())

    def named(label, title):
        TDataStd_Name.Set_s(label, TCollection_ExtendedString(title))
        return label

    def add(parent, child, x, y, z, angle=0):
        location = gp_Trsf()
        location.SetRotation(gp_Ax1(gp_Pnt(), gp_Dir(0, 0, 1)), angle)
        location.SetTranslationPart(gp_Vec(x, y, z))
        tool.AddComponent(parent, child, TopLoc_Location(location))

    root = named(tool.NewShape(), f"Testmodell_{number:03}")
    assembly = root
    for level in range(depth):
        subassembly = named(tool.NewShape(), f"Ebene_{level}")
        add(assembly, subassembly, 3, 0, 0)
        assembly = subassembly

    expected = {}
    joints = {}
    bodies = {"base": "Basis"}
    branch = number > 20 and number % 2 == 1
    thin = 51 <= number <= 75
    for index in range(links + 1):
        body = f"arm_{index}" if index else "base"
        title = f"Teil_{index}"
        width = 17 + (number + index) % 12
        if index and (number + index) % 3 == 0:
            shape = BRepPrimAPI_MakeCylinder(width / 2, 0.02 if thin else 12).Shape()
        else:
            shape = BRepPrimAPI_MakeBox(width, 18, 0.04 if thin and index else 10).Shape()
        part = named(tool.AddShape(shape), title)
        x, y, z = 65 * index, 42 * (index % 2), 8 * index
        angle = math.pi / 6 if index and (number + index) % 2 == 0 else 0
        add(assembly, part, x, y, z, angle)
        pivot = (x + 3 * depth, y, z)
        expected[(title, pivot)] = (body, angle)
        if index:
            bodies[body] = f"Arm {index}"
            parent = "base" if index == 1 or (branch and index % 2 == 0) else f"arm_{index - 1}"
            slide = (number + index) % 3 == 0
            limit, speed = (20, 20) if slide else (1, 1)
            joints[body] = Joint(parent, body, "prismatic" if slide else "revolute",
                                 pivot, (1, 0, 0) if slide else (0, 0, 1),
                                 -limit, limit, speed)

    if extra:
        mounting = named(tool.AddShape(BRepPrimAPI_MakeBox(4, 5, 3).Shape()), "Anbauteil")
        for index in range(extra):
            x, y, z = 9 * (index % 26), -100 - 9 * (index // 26), 0
            add(assembly, mounting, x, y, z)
            expected[("Anbauteil", (x + 3 * depth, y, z))] = ("base", 0)

    tool.UpdateAssemblies()
    writer = STEPCAFControl_Writer()
    require(writer.Transfer(document), "STEP-Transfer im Generator fehlgeschlagen.")
    require(writer.Write(str(path)) == IFSelect_RetDone, "STEP-Datei konnte nicht geschrieben werden.")
    return expected, bodies, joints


def compare_import(cad, expected):
    owners = {}
    seen = set()
    for key, row in cad.occurrences.items():
        if row["definition"] is None:
            continue
        placement = row["placement_mm"]
        identity = (row["name"], tuple(round(axis[3], 6) for axis in placement))
        require(identity in expected and identity not in seen,
                f"Unerwartetes oder doppeltes Vorkommen {identity}.")
        body, angle = expected[identity]
        cosine, sine = math.cos(angle), math.sin(angle)
        rotation = ((cosine, -sine, 0), (sine, cosine, 0), (0, 0, 1))
        require(all(abs(row[j] - axis[j]) < 1e-8
                    for row, axis in zip(placement, rotation) for j in range(3)),
                f"Unerwartete Drehung für {identity}.")
        seen.add(identity)
        owners[key] = body
    require(seen == expected.keys(), f"Fehlende Vorkommen: {expected.keys() - seen}.")
    return owners


def verify_preview(joints):
    body, joint = next(iter(joints.items()))
    x, y, z = joint.pivot_mm
    point = (x + 10, y, z)
    value = 5 if joint.kind == "prismatic" else math.pi / 4
    expected = ((x + 15, y, z) if joint.kind == "prismatic"
                else (x + math.sqrt(50), y + math.sqrt(50), z))
    actual = pose_point(body, joints, {body: value}, point)
    require(math.dist(expected, actual) < 1e-8, f"Vorschau: Soll {expected}, Ist {actual}.")


def verify_bundle(bundle, source, bodies, owners):
    with ZipFile(bundle) as archive:
        manifest = json.loads(archive.read("model.json"))
        checksum = hashlib.sha256(source.read_bytes()).hexdigest()
        require(hashlib.sha256(archive.read("source.step")).hexdigest() == checksum
                and manifest["source_sha256"] == checksum, "STEP-Prüfsumme im Export stimmt nicht.")
        require(manifest["owners"] == owners, "Körperzuordnung im Export stimmt nicht.")
        for name in ("robot.urdf", "robot.srdf"):
            require(archive.read(name), f"{name} fehlt oder ist leer.")
        for body in bodies:
            mesh = archive.read(f"meshes/{body}.stl")
            count, = struct.unpack_from("<I", mesh, 80)
            require(count and len(mesh) == 84 + 50 * count, f"Ungültiges STL für {body}.")


def simulation(bundle, domain, temporary, details):
    with tempfile.TemporaryDirectory(dir=temporary) as ros_output:
        result = subprocess.run(
            ["/usr/bin/python3", str(ROS_CHECK), "--rviz", "--domain", str(domain),
             "--output", ros_output, str(bundle)], capture_output=True, text=True,
            errors="replace", check=False,
        )
        records = [json.loads(line) for line in result.stdout.splitlines()
                   if line.startswith('{"bundle":')]
        if result.returncode:
            details.append("Ausgabe der ROS-Prüfung\n" + (result.stderr + result.stdout)[-5000:])
            for path in sorted(Path(ros_output).glob("RoboterImport/logs/*.log"))[-2:]:
                details.append("ROS-Launch-Ausgabe\n" + path.read_text(errors="replace")[-3500:])
        if not records:
            raise ValueError(f"ROS-Prüfung ohne Simulationsergebnis (Exitcode {result.returncode}).")
        record = records[0]
        motion = record["outcome"]
        require(isinstance(motion, dict) and "actual" in motion,
                f"Keine ausgeführte Bewegung: {motion}.")
        details.append(f"RViz gestartet ({record['startup_s']:.3f} s). MoveIt hat die Bewegung "
                       f"geplant und ausgeführt. Der Sollwert lag bei {motion['target']:.6g}. "
                       f"Die Gelenkrückmeldung war {motion['actual']} (rad bzw. m).")
        require(result.returncode == 0, f"ROS-Nachprüfung fehlgeschlagen (Exitcode {result.returncode}).")


def check_case(number, output, temporary, ros_domain, valid_source):
    source = output / "modelle" / f"stress-{number:03}.stp"
    bundle = temporary / f"stress-{number:03}.zip"
    valid = number <= MODEL_COUNT
    category, links, depth, extra = design(number) if valid else ("Fehlerfälle", 0, 0, 0)
    steps = dict.fromkeys(("Import und Netz", "Vorschau", "Export", "RViz und Bewegung"), SKIPPED)
    details = []
    error = ""
    stage = "Erzeugung"
    try:
        if valid:
            expected, bodies, joints = generate(source, number, links, depth, extra)
            details.append(f"Erwartet wurden {len(expected)} Bauteilvorkommen, {depth} zusätzliche "
                           f"Baugruppenebenen, {len(joints)} Gelenke ({sum(j.kind == 'prismatic' for j in joints.values())} "
                           f"Schubgelenke), {extra} zusätzliche Anbauteile.")
        else:
            fraction = (number - MODEL_COUNT) * 5
            source.write_bytes(valid_source[:len(valid_source) * fraction // 100])
            details.append(f"Absichtlich bei {fraction} % der Originallänge abgeschnitten. "
                           "Erwartet wird eine verständliche Ablehnung beim Import.")

        stage = "Import und Netz"
        start = time.monotonic()
        try:
            cad = read_step(source)
        except ValueError as exc:
            if valid or "nicht vollständig gelesen" not in str(exc):
                raise
            steps[stage] = "Erwartet abgelehnt"
            details.append(f"Die Anwendung meldete „{exc}“")
            return source, category, steps, details, error
        require(valid, "Beschädigte Datei wurde angenommen.")
        owners = compare_import(cad, expected)
        triangles = sum(len(face.triangles) for faces in cad.definitions.values() for face in faces)
        require(triangles and not cad.unmeshed, f"Unvollständige Vernetzung: {cad.unmeshed}.")
        steps[stage] = "Bestanden"
        details.append(f"Import und Vernetzung dauerten {time.monotonic() - start:.3f} s. "
                       f"{len(owners)} Vorkommen hatten die erwartete Platzierung und Drehung. "
                       f"Die Netze umfassten {triangles} Dreiecke über alle Definitionen.")

        stage = "Vorschau"
        verify_preview(joints)
        steps[stage] = "Bestanden"
        details.append("Der berechnete Vorschaupunkt am ersten Gelenk traf den Sollpunkt.")

        stage = "Export"
        start = time.monotonic()
        export_bundle(bundle, cad, bodies, owners, joints)
        verify_bundle(bundle, source, bodies, owners)
        steps[stage] = "Bestanden"
        details.append(f"Export und Prüfung dauerten {time.monotonic() - start:.3f} s. "
                       "Original-STEP, Körperzuordnung, URDF, SRDF und STL waren vollständig.")

        if number in SIMULATION_CASES:
            stage = "RViz und Bewegung"
            if ros_domain is None:
                steps[stage] = "Offen"
                details.append("ROS-Prüfung wurde für diesen Lauf nicht aktiviert.")
            else:
                simulation(bundle, ros_domain, temporary, details)
                steps[stage] = "Bestanden"
    except (OSError, ValueError, RuntimeError, TypeError, KeyError, struct.error) as exc:
        error = f"{stage}: {type(exc).__name__}: {exc}"
        if stage in steps:
            steps[stage] = "Fehler"
        for later in list(steps)[list(steps).index(stage) + 1 if stage in steps else 0:]:
            if later != "RViz und Bewegung" or number in SIMULATION_CASES:
                steps[later] = "Blockiert"
    finally:
        bundle.unlink(missing_ok=True)
    return source, category, steps, details, error


def write_report(output, results, elapsed, commit):
    counts = Counter("Fehler" if error else "Erwartet abgelehnt" if
                     "Erwartet abgelehnt" in steps.values() else "Offen" if
                     "Offen" in steps.values() else "Bestanden"
                     for _, _, steps, _, error in results)
    lines = ["# STEP-Stresstest der Roboterpipeline", "",
             f"Git-Stand `{commit}` · Laufzeit {elapsed:.1f} s", "",
             f"**{len(results)} Fälle** · {counts['Bestanden']} bestanden · "
             f"{counts['Erwartet abgelehnt']} erwartet abgelehnt · "
             f"{counts['Fehler']} Fehler · {counts['Offen']} offen.", "",
             "Die Vorschauprüfung verwendet den Rechenkern. Die RViz-Prüfung startet die "
             "Anwendung und prüft die simulierte Gelenkrückmeldung. Die grafische Darstellung "
             "und manuelle Bedienung werden in diesem Lauf nicht bewertet.", "",
             "## Fehlerübersicht", ""]
    lines.extend([f"- [{source.name}](#{source.stem}) · {error.replace(chr(10), ' ')}"
                  for source, _, _, _, error in results if error] or ["Keine Fehler erfasst."])
    lines += ["", "## Modellübersicht", "",
              "| Modell | Kategorie | Import und Netz | Vorschau | Export | RViz und Bewegung |",
              "| --- | --- | --- | --- | --- | --- |"]
    for source, category, steps, _, _ in results:
        lines.append(f"| [{source.name}](#{source.stem}) | {category} | "
                     + " | ".join(steps.values()) + " |")
    lines += ["", "## Ergebnisse pro Datei", ""]
    for source, category, steps, details, error in results:
        lines += [f"### {source.stem}", "",
                  f"[{source.name}](modelle/{source.name}) · {category}" if source.is_file()
                  else f"{source.name} · Erzeugung fehlgeschlagen", "",
                  *[f"- **{stage}** · {state}" for stage, state in steps.items()], ""]
        for detail in details:
            lines += (["~~~text", detail, "~~~", ""] if "\n" in detail else [detail, ""])
        if error:
            lines += [f"**Fehler** · {error}", ""]
    target = output / "Stresstestbericht.md"
    pending = target.with_suffix(".tmp")
    pending.write_text("\n".join(lines) + "\n", encoding="utf-8")
    pending.replace(target)
    return counts["Fehler"]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="Neuer Ausgabeordner")
    parser.add_argument("--ros-domain", type=int, help="Isolierte ROS-Domain für vier RViz-Prüfungen")
    args = parser.parse_args()
    args.output = args.output.resolve()
    (args.output / "modelle").mkdir(parents=True, exist_ok=False)
    commit = subprocess.check_output(["git", "rev-parse", "--short", "HEAD"], text=True).strip()
    start = time.monotonic()
    results = []
    valid_source = b""
    with tempfile.TemporaryDirectory() as temporary:
        for number in range(1, MODEL_COUNT + NEGATIVE_COUNT + 1):
            result = check_case(number, args.output, Path(temporary), args.ros_domain, valid_source)
            if number <= MODEL_COUNT and not valid_source and result[0].is_file():
                valid_source = result[0].read_bytes()
            results.append(result)
            errors = write_report(args.output, results, time.monotonic() - start, commit)
    print(args.output / "Stresstestbericht.md")
    return int(bool(errors))


if __name__ == "__main__":
    raise SystemExit(main())

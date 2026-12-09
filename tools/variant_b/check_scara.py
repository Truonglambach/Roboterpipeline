"""Optional end-to-end regression using the local Stäubli SCARA STEP fixture."""
import argparse
from hashlib import sha256
import json
import math
from pathlib import Path
import struct
from tempfile import TemporaryDirectory
from time import perf_counter
import tkinter as tk
import sys
import xml.etree.ElementTree as ET
from zipfile import ZipFile

from app import Assistant
from cad import read_step
from geometry import Formula
from model import export_bundle, leaves, pose_point


SCARA_SHA256 = "1335f5f66b5ab18cbb708ec99f55ea98fe52386414f979a4c15ce090e97154c8"


def check(source, output):
    start = perf_counter()
    cad = read_step(source)
    seconds = perf_counter()-start
    assert cad.sha256 == SCARA_SHA256, "Different fixture: inspect and qualify its axes separately."
    assert len(cad.occurrences) == 12 and len(leaves(cad)) == 9 and not cad.unmeshed
    triangle_count = sum(len(face.triangles) for key in leaves(cad)
                         for face in cad.definitions[cad.occurrences[key]["definition"]])
    root = tk.Tk()
    geometry = {}
    with TemporaryDirectory() as directory:
        app = Assistant(root, Path(directory))
        try:
            app.show_model(cad, source.name)
            root.update()

            def select(key):
                app.tree.selection_set(key)
                app.select_tree()
                app.confirm_guide()

            app.start_base()
            select("1.1.1")
            for joint_index, key, x, kind in (
                    (1, "1.1.2", 0, "Drehgelenk"), (2, "1.1.3", 110, "Drehgelenk"),
                    (3, "1.1.4", 220, "Schubgelenk")):
                app.start_joint()
                select(key)
                if joint_index > 1:
                    assert app.selected_axis is None, "Axis alternative needs explicit confirmation."
                    options = [index for index, (_, (pivot, _), _) in enumerate(app.options)
                               if math.isclose(pivot[0], x, abs_tol=.02)]
                    assert len(options) == 1, app.options
                    app.axis_choice.current(options[0])
                    app.axis_choice.event_generate("<<ComboboxSelected>>")
                    root.update()
                assert app.selected_axis is not None
                pivot, axis = app.selected_axis[1]
                assert math.isclose(pivot[0], x, abs_tol=.02) and math.isclose(abs(axis[2]), 1)
                if axis[2] < 0:
                    app.flip_axis()
                app.kind.set(kind)
                bound = 25 if kind == "Schubgelenk" else 100
                app.put(app.limits, (-bound, bound, 5))
                app.save_joint()
                assert f"body_{joint_index}" in app.joints
                report = app.geometry_report()
                geometry[f"joint_{joint_index}"] = dict(report)
                formulas = "\n".join(line.tex for _, lines in report for line in lines
                                     if isinstance(line, Formula))
                assert r"Z_{\mathrm{Sockel}}=0{,}000\,\mathrm{mm}" in formulas
                assert r"\left|\mathbf{u}_A\cdot\mathbf{u}_B\right|\approx 1{,}000000" in formulas
                if joint_index == 2:
                    assert r"\left(110{,}000;\,0{,}012;\,20{,}000\right)" in formulas
                    assert "Radien dürfen hier verschieden sein." in dict(report)["Radien und axiale Bereiche"]

            values = {"body_1": math.pi/2, "body_2": math.pi/2, "body_3": 6}
            requested = (220, .01171523, 275)
            expected = (-110.01171523, 110, 281)
            moved = pose_point("body_3", app.joints, values, requested)
            assert math.dist(moved, expected) < .02, moved
            assert pose_point("base", app.joints, values, requested) == requested
            assert len(app.moving_parts("body_3")) == 5
            assert set(app.owners) == leaves(cad)
            assert app.owners["1.1.5"] == "base"
            export_bundle(output, cad, app.bodies, app.owners, app.joints)
            app.show_model(cad, source.name)
            assert set(app.joints) == {"body_1", "body_2", "body_3"}
            app.set_combo(app.child, "body_2")
            app.load_joint()
            assert dict(app.geometry_report()) == geometry["joint_2"] | {
                key: value for key, value in app.geometry_report() if key.startswith("Gelenk 3")
            }
            root.update()
            app.viewer.draw()
            assert len(app.viewer.marks) == 3 and all(mark.faces for mark in app.viewer.marks)
            measures = {measure.name: measure.value for measure in app.viewer.dimensions}
            assert math.isclose(measures["H"], 345, abs_tol=.002)
            assert math.isclose(measures["ΔX"], 110, abs_tol=.002)
            assert math.isclose(measures["ΔZ"], 20, abs_tol=.002)
            for index in (1, 2):
                root.update_idletasks()
                app.viewer.draw()
                label = next(item for item in app.viewer.joint_pick_data
                             if app.viewer.type(item) == "text"
                             and app.viewer.itemcget(item, "text") == f"Gelenk {index}")
                x, y = (round(value) for value in app.viewer.coords(label))
                app.viewer.event_generate("<ButtonPress-1>", x=x, y=y)
                app.viewer.event_generate("<ButtonRelease-1>", x=x, y=y)
                assert app.choose(app.child) == f"body_{index}"
                assert app.current_axis().child == f"body_{index}"
            root.update_idletasks()
            app.viewer.draw()
            dimension_labels = [app.viewer.itemcget(item, "text")
                                for item in app.viewer.find_withtag("dimension")
                                if app.viewer.type(item) == "text"]
            assert any(value.startswith("Gesamt Z") for value in dimension_labels)
            assert any(value.startswith("Höhe 345") for value in dimension_labels)
            assert sum(len(part) for _, part in app.viewer.faces) == triangle_count
            assert app.viewer.joint_pick_data
            app.geometry.show()
            root.update()
            text = app.geometry.text
            assert len(text.image_names()) >= 20
            assert text.get("1.0", "2.0").strip() == "Rechnung · Gelenk 2"
            assert r"\sqrt" not in text.get("1.0", "end")
            assert all(0 < image.width() <= text.winfo_width() - 32
                       for image in app.geometry.images.values())
            app.geometry.close()
            live = app.kinematics

            def displayed():
                settled = tk.BooleanVar(value=False)
                root.after(100, lambda: settled.set(True))
                root.wait_variable(settled)
                return live.display.get("1.0", "end")

            live.show()
            initial = displayed()
            assert "6 × 3" in initial
            assert all(f"Gelenk {index}" in initial for index in (1, 2, 3))
            app.preview_joint("32")
            rotated = displayed()
            app.viewer.draw()
            assert app.viewer.find_withtag("dimension")
            assert rotated != initial and "+32.00°" in rotated
            assert rotated.count("JACOBI-MATRIX") == 1
            assert rotated.count("┌") == initial.count("┌") == 3
            assert rotated.split("JACOBI-MATRIX")[1] != initial.split("JACOBI-MATRIX")[1]
            live.endpoint.current(0)
            live.endpoint.event_generate("<<ComboboxSelected>>")
            assert "6 × 1" in displayed()
            live.close()
        finally:
            app.close()

    with ZipFile(output) as archive:
        assert archive.testzip() is None
        assert sha256(archive.read("source.step")).hexdigest() == cad.sha256
        robot = ET.fromstring(archive.read("robot.urdf"))
        joints = robot.findall("joint")
        assert [joint.get("type") for joint in joints] == ["revolute", "revolute", "prismatic"]
        assert float(joints[-1].find("limit").get("upper")) == .025
        exported_triangles = sum(struct.unpack_from("<I", archive.read(name), 80)[0]
                                 for name in archive.namelist() if name.endswith(".stl"))
        assert exported_triangles == triangle_count
    assert sha256(source.read_bytes()).hexdigest() == SCARA_SHA256
    print(json.dumps(dict(sha256=cad.sha256, parse_seconds=round(seconds, 3), occurrences=9,
                          exported_triangles=exported_triangles, geometric_axes_x_mm=[0, 110, 220],
                          moved_point_mm=moved, bundle=output.name, geometry=geometry),
                     indent=2, ensure_ascii=False))


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("step", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    check(args.step, args.output)

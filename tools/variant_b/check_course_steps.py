"""Exercise the actual six course STEP files through the Roboter-Import GUI."""

import argparse
from hashlib import sha256
import json
import math
from pathlib import Path
from statistics import median, quantiles
import sys
from tempfile import TemporaryDirectory
from time import perf_counter, sleep
import tkinter as tk
import traceback
from unittest.mock import patch
from xml.etree import ElementTree
from zipfile import ZipFile

from app import Assistant
from kinematics import transforms_and_jacobian


ROTATION = ("Drehgelenk", (0, 0, 1), 30)
FIRST_ARM = ("1.2", "base", (0, 0, 2), ROTATION)
SECOND_ARM = ("1.3", "body_1", (80, 0, 26), ROTATION)
CASES = (
    (FIRST_ARM,),
    (("1.2", "base", (-10, 0, 16), ("Schubgelenk", (1, 0, 0), 8)),),
    (FIRST_ARM, SECOND_ARM),
    (FIRST_ARM, SECOND_ARM,
     ("1.4", "body_2", (132, 0, 35), ("Schubgelenk", (0, 0, 1), 8)),
     ("1.5", "body_3", (0, 0, 0), ("Starr", (0, 0, 1), 0))),
    (FIRST_ARM, ("1.3", "base", (108, 0, 2), ROTATION)),
    (),
)
MOVED_PARTS = (
    ({"1.2"},),
    ({"1.2"},),
    ({"1.2", "1.3"}, {"1.3"}),
    ({"1.2", "1.3", "1.4", "1.5"}, {"1.3", "1.4", "1.5"}, {"1.4", "1.5"}),
    ({"1.2"}, {"1.3.1", "1.3.2"}),
    (),
)


def finish_job(app):
    deadline = perf_counter() + 30
    while app.job is not None and perf_counter() < deadline:
        app.root.update()
        sleep(.005)
    assert app.job is None, "Dateivorgang nach 30 s noch aktiv"
    app.root.update()
    app.viewer.draw()


def select(app, occurrence):
    app.tree.selection_set(occurrence)
    app.root.update()
    assert not app.guide_button.instate(["disabled"])
    app.guide_button.invoke()
    app.root.update()


def enter_axis(app, kind, point, direction):
    app.kind.set(kind)
    app.update_units()
    app.put(app.pivot, point)
    app.put(app.axis, direction)
    app.learning_check.invoke()
    app.root.update()


def pick_dimension(app):
    view = app.viewer
    view.draw()
    measure = next(item for item, data in view.dimension_pick_data.items()
                   if data.name == "Gesamt X" and view.type(item) == "text")
    x, y = map(round, view.coords(measure))
    stage = view.gl.surface if view.gl else view
    camera = view.angle, view.zoom, view.offset
    for event in ("<ButtonPress-1>", "<ButtonRelease-1>"):
        stage.event_generate(event, x=x, y=y)
    view.draw()
    assert view.focused_dimension.name == "Gesamt X"
    assert set(view.dimension_pick_data.values()) == {view.focused_dimension}
    stage.focus_force()
    app.root.update()
    stage.event_generate("<Escape>")
    assert view.focused_dimension is None
    assert (view.angle, view.zoom, view.offset) == camera


def measure_frames(app, metric, step):
    times = []
    for index in range(24):
        started = perf_counter()
        step(index)
        app.viewer.draw()
        app.root.update_idletasks()
        times.append((perf_counter() - started) * 1000)
    return {f"{metric}_{key}_ms": round(value, 2) for key, value in (
        ("median", median(times)), ("p95", quantiles(times, n=20)[18]), ("max", max(times)),
    )}


def check(source, case, moved_parts, output, opengl, benchmark):
    digest = sha256(source.read_bytes()).hexdigest()
    with TemporaryDirectory() as profile:
        app = Assistant(tk.Tk(), Path(profile), use_opengl=opengl)
        try:
            with patch("app.messagebox.showerror", side_effect=AssertionError):
                result = check_gui(app, source, case, moved_parts, output, opengl, benchmark)
        finally:
            app.close()
    assert sha256(source.read_bytes()).hexdigest() == digest
    return result | {"sha256": digest}


def check_gui(app, source, case, moved_parts, output, opengl, benchmark):
    app.root.update()
    started = perf_counter()
    with patch("app.filedialog.askopenfilename", return_value=str(source)):
        app.open_button.invoke()
    finish_job(app)
    result = {"import_ms": round((perf_counter() - started) * 1000, 2)}
    view = app.viewer
    assert app.cad and set(app.owners) == set(view.gl.objects if view.gl else
                                              (key for key, _ in view.pick_data.values()))
    assert (view.gl is not None) == opengl, app.status.get()
    assert len(view.overall_dimensions) == 3
    pick_dimension(app)
    if benchmark:
        yaw, pitch = view.angle

        def orbit(index):
            view.angle = yaw + .012 * index, pitch
            view.request_interactive()

        result.update(measure_frames(app, "orbit", orbit))
        view.fit()
        parts = sorted(app.owners)

        def highlight(index):
            app.tree.selection_set(parts[index % len(parts)])
            app.select_tree()

        result.update(measure_frames(app, "select", highlight))
    app.learning_toggle.invoke()
    app.all_measurements.set(True)
    app.start_base()
    select(app, "1.1")
    assert app.base_parts == {"1.1"}

    if not case:
        app.start_joint()
        select(app, "1.2")
        assert app.cad_reference is None
        assert sorted(point[0] for _, (point, _), _ in app.study_candidates) == [0, 108]
        for index, (_, (point, direction), _) in enumerate(app.study_candidates):
            app.measure_choice.current(index)
            app.measure_choice.event_generate("<<ComboboxSelected>>")
            app.root.update()
            assert app.cad_reference == app.study_candidates[index]
            assert not app.learning_checked and app.preview.instate(["disabled"])
            assert app.viewer.reference_overlay == (point, direction)
            enter_axis(app, "Drehgelenk", point, direction)
            assert app.learning_checked
            assert not app.joints
            app.preview_joint("3")
            view.draw()
            assert math.isclose(view.values["body_1"], math.radians(3))
        if benchmark:
            result.update(measure_frames(app, "preview",
                                         lambda index: app.preview_joint(str(index * .2))))
        app.guide_cancel.invoke()
        assert app.guide_phase is None and not app.joints

    for number, (occurrence, parent, point, (kind, direction, limit)) in enumerate(case, 1):
        app.start_joint()
        if app.guide_parent != parent:
            app.guide_reparent.invoke()
            select(app, "1.1")
        assert app.guide_parent == parent
        select(app, occurrence)
        assert app.guide_phase == "axis"
        assert all(field.get() == "" for field in app.pivot)
        if limit:
            assert len(app.study_candidates) == 1, app.study_candidates
            _, (reference, axis), _ = app.cad_reference
            assert math.dist(reference, point) < .001 and math.dist(axis, direction) < .001
            assert "Punkt auf der Achse" in app.measure_label.cget("text")
            assert view.reference_overlay == (reference, axis)
        enter_axis(app, kind, point, direction)
        assert app.learning_checked, app.status.get()
        app.put(app.limits, (-limit, limit, 5))
        app.save_joint_button.invoke()
        assert f"body_{number}" in app.joints, app.status.get()
        app.root.update()

    if case:
        for number, occurrences in enumerate(moved_parts, 1):
            child = f"body_{number}"
            app.pick_joint(child)
            view.draw()
            before = dict(view.gl.poses) if view.gl else None
            value = 5 if app.joints[child].kind == "prismatic" else 20
            app.preview_joint(str(value))
            view.draw()
            assert app.moving_parts(child) == occurrences
            if before is not None:
                assert {key for key, pose in before.items() if pose != view.gl.poses[key]} == occurrences
            app.reset_preview()
        target = f"body_{len(case)}"
        _, columns = transforms_and_jacobian(app.joints, {}, target)
        expected = 1 if source.name.startswith("05-") else sum(step[3][2] > 0 for step in case)
        assert len(columns) == expected
        app.geometry.show()
        app.kinematics.show()
        settled = tk.BooleanVar(app.root, value=False)
        app.root.after(70, lambda: settled.set(True))
        app.root.wait_variable(settled)
        assert app.geometry.images
        assert f"6 × {expected}" in app.kinematics.display.get("1.0", "end")
        app.geometry.close()
        app.kinematics.close()
        if benchmark:
            app.pick_joint("body_1")
            result.update(measure_frames(app, "preview",
                                         lambda index: app.preview_joint(str(index * .25))))
            app.reset_preview()
    app.root.update()

    bundle = output / f"{source.stem}.zip"
    with patch("app.filedialog.asksaveasfilename", return_value=str(bundle)):
        app.export_button.invoke()
    finish_job(app)
    with ZipFile(bundle) as archive:
        assert archive.testzip() is None
        assert archive.read("source.step") == source.read_bytes()
        manifest = json.loads(archive.read("model.json"))
        assert manifest["owners"] == app.owners
        urdf = ElementTree.fromstring(archive.read("robot.urdf"))
        semantic = ElementTree.fromstring(archive.read("robot.srdf"))
        exported = {node.find("child").get("link"): node for node in urdf.findall("joint")}
        assert set(exported) == set(app.joints)
        assert {node.get("name") for node in semantic.findall("group/joint")} == {
            f"joint_{child}" for child, joint in app.joints.items() if joint.kind != "fixed"
        }
        for child, joint in app.joints.items():
            node = exported[child]
            assert node.get("type") == joint.kind and node.find("parent").get("link") == joint.parent
            if joint.kind != "fixed":
                factor = .001 if joint.kind == "prismatic" else 1
                assert math.dist(tuple(map(float, node.find("axis").get("xyz").split())), joint.axis) < .001
                for attr, value in (("lower", joint.lower), ("upper", joint.upper), ("velocity", joint.speed)):
                    assert math.isclose(float(node.find("limit").get(attr)), value * factor)
        assert all(f"meshes/{body}.stl" in archive.namelist() for body in app.bodies)
    saved = dict(app.joints), dict(app.owners), set(app.base_parts)
    with TemporaryDirectory() as directory:
        renamed = Path(directory) / source.with_suffix(".step").name
        renamed.write_bytes(source.read_bytes())
        app.import_step(str(renamed))
        finish_job(app)
    assert (app.joints, app.owners, app.base_parts) == saved
    with patch("app.messagebox.askyesno", return_value=True):
        app.reset_setup_button.invoke()
    app.import_step(str(source))
    finish_job(app)
    assert not app.joints and not app.base_parts and set(app.owners.values()) == {"base"}
    return result | {"joints": len(case), "parts": len(app.owners), "file": source.name}


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--canvas", action="store_true")
    parser.add_argument("--benchmark", action="store_true")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    models = Path(__file__).resolve().parents[2] / "docs/lehre/modelle"
    sources = sorted(models.glob("*.stp"))
    assert len(sources) == len(CASES)
    failed = False
    for source, case, moved in zip(sources, CASES, MOVED_PARTS, strict=True):
        try:
            result = check(source, case, moved, args.output, not args.canvas, args.benchmark)
            print(json.dumps(result, ensure_ascii=False), flush=True)
        except Exception:
            failed = True
            print(f"FAILED {source.name}", flush=True)
            traceback.print_exc()
    return int(failed)


if __name__ == "__main__":
    raise SystemExit(main())

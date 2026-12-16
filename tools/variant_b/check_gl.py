"""Optional native viewport integration check with the local Stäubli SCARA."""
from pathlib import Path
import math
from tempfile import TemporaryDirectory
import tkinter as tk

from argparse import ArgumentParser

from app import Assistant
from cad import read_step


def main():
    parser = ArgumentParser(description="Exercise the native OpenGL SCARA workflow.")
    parser.add_argument("step", type=Path)
    parser.add_argument("output", type=Path, help="Local output directory for viewport images")
    args = parser.parse_args()
    source, output = args.step, args.output
    output.mkdir(parents=True, exist_ok=True)
    cad = read_step(source)
    with TemporaryDirectory() as profile:
        root = tk.Tk()
        app = Assistant(root, Path(profile), use_opengl=True)
        root.update()
        app.show_model(cad, source.name)
        root.update()
        assert app.viewer.gl, app.status.get()
        gl = app.viewer.gl
        viewer = app.viewer
        assert cad.sha256 == "1335f5f66b5ab18cbb708ec99f55ea98fe52386414f979a4c15ce090e97154c8"
        assert len(gl.objects) == 9
        def screenshot(name):
            app.viewer.draw()
            root.update()
            assert gl.view.Dump(str(output / f"{name}.png"))
        screenshot("GPU-Import")
        assert len(gl.labels) >= 5
        assert app.viewer.gl, app.status.get()
        w, h = gl.surface.winfo_width(), gl.surface.winfo_height()
        hit_points = {}
        for y in range(10, h, 12):
            for x in range(10, w, 12):
                hit = gl.face_at(x, y)
                overlay = viewer.find_overlapping(x-3, y-3, x+3, y+3)
                if hit is not None and not any(item in viewer.dimension_pick_data for item in overlay):
                    key, face = hit
                    assert face in cad.definitions[cad.occurrences[key]["definition"]]
                    if key not in hit_points:
                        hit_points[key] = (x, y)
        print("Visible picks", hit_points)
        assert "1.1.1" in hit_points and "1.1.2" in hit_points
        app.learning_toggle.invoke()
        app.start_base()
        x, y = hit_points["1.1.1"]
        gl.surface.event_generate("<ButtonPress-1>", x=x, y=y)
        gl.surface.event_generate("<ButtonRelease-1>", x=x, y=y)
        assert app.guide_parts == {"1.1.1"}, app.guide_parts
        app.confirm_guide()
        app.start_joint()
        app.tree.selection_set("1.1.2")
        app.select_tree()
        app.confirm_guide()
        root.update()
        screenshot("GPU-Masse")
        assert app.viewer.reference_overlay
        app.kind.set("Drehgelenk")
        app.put(app.pivot, app.cad_reference[1][0])
        app.direction_picker.set("Senkrecht nach oben (+Z)")
        app.select_direction()
        app.check_learning()
        app.put(app.limits, (-30, 30, 5))
        app.save_joint()
        stationary = gl.poses["1.1.1"]
        app.preview_joint("20")
        root.update()
        screenshot("GPU-Bewegung")
        assert app.viewer.values["body_1"] == math.radians(20)
        assert app.viewer.gl is gl
        assert gl.poses["1.1.1"] == stationary
        assert math.isclose(gl.poses["1.1.2"][0][0], math.cos(math.radians(20)))
        app.reset_preview()
        screenshot("GPU-Gelenkschild")
        label = next(item for item, child in viewer.joint_pick_data.items()
                     if child == "body_1" and viewer.type(item) == "text")
        x, y = map(round, viewer.coords(label))
        gl.surface.event_generate("<ButtonPress-1>", x=x, y=y)
        gl.surface.event_generate("<B1-Motion>", x=x+24, y=y)
        screenshot("GPU-Gelenkziehen")
        assert math.isclose(viewer.values["body_1"], .3)
        assert math.isclose(gl.poses["1.1.2"][0][0], math.cos(.3))
        assert app.kinematics.focus_joint == "body_1"
        gl.surface.event_generate("<ButtonRelease-1>", x=x+24, y=y)
        assert app.kinematics.window is None
        app.reset_preview()
        app.start_joint()
        app.tree.selection_set("1.1.3")
        app.select_tree()
        app.confirm_guide()
        assert app.guide_phase == "axis" and app.guide_parent == "body_1", app.status.get()
        index = next(i for i, (_, (point, _), _) in enumerate(app.study_candidates)
                     if math.isclose(point[0], 110, abs_tol=.01))
        app.measure_choice.current(index)
        app.select_study_candidate()
        root.update()
        assert any(measure.name == "ΔZ" for measure in viewer.dimensions), viewer.dimensions
        screenshot("GPU-Versatz")
        item = next(item for item, measure in viewer.dimension_pick_data.items()
                    if measure.name == "ΔZ" and viewer.type(item) == "text")
        assert viewer.itemcget(item, "text").startswith("Versatz Z 20 mm")
        before = viewer.angle, viewer.zoom, viewer.offset
        x, y = map(round, viewer.coords(item))
        gl.surface.event_generate("<ButtonPress-1>", x=x, y=y)
        gl.surface.event_generate("<ButtonRelease-1>", x=x, y=y)
        assert viewer.focused_dimension.name == "ΔZ"
        assert viewer.zoom > before[1]
        screenshot("GPU-Massfokus")
        assert set(viewer.dimension_pick_data.values()) == {viewer.focused_dimension}
        gl.surface.focus_force()
        root.update()
        gl.surface.event_generate("<Escape>")
        assert viewer.focused_dimension is None
        assert (viewer.angle, viewer.zoom, viewer.offset) == before
        app.opengl.set(False)
        app.toggle_opengl()
        root.update()
        app.viewer.draw()
        assert app.viewer.gl is None and app.viewer.pick_data
        app.opengl.set(True)
        app.toggle_opengl()
        root.update()
        app.viewer.draw()
        assert app.viewer.gl is not None and app.viewer.gl is not gl, app.status.get()
        app.close()
        print("OpenGL import, face picking, 20 degree motion, 20 mm Z offset focus, Esc and Tk fallback OK")


if __name__ == "__main__":
    main()

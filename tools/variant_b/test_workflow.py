"""Exercise STEP occurrences, actual face clicks, preview and portable export."""
from dataclasses import replace
import hashlib
import json
import math
from pathlib import Path
import struct
import sys
import tempfile
import tkinter as tk
from types import SimpleNamespace
import unittest
import xml.etree.ElementTree as ET
from unittest.mock import patch
from zipfile import ZipFile

from app import Assistant
from cad import Face, read_step
from geometry import AxisView, base_floor, dimensions, joint_marks
from guide import axis_options, check_study_axis, explain_axis, load_chain, save_chain, suggest_axis
from kinematics import transforms_and_jacobian, world_transforms
from model import Joint, export_bundle, pose_point, validate
from view import DEFAULT_ANGLE, IDLE_DETAIL_MS, Viewer
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder
from OCP.STEPCAFControl import STEPCAFControl_Writer
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDocStd import TDocStd_Document
from OCP.TopLoc import TopLoc_Location
from OCP.XCAFDoc import XCAFDoc_DocumentTool
from OCP.gp import gp_Trsf, gp_Vec


def fixture(filename):
    document = TDocStd_Document(TCollection_ExtendedString("BinXCAF"))
    tool = XCAFDoc_DocumentTool.ShapeTool_s(document.Main())

    def named(label, text):
        TDataStd_Name.Set_s(label, TCollection_ExtendedString(text))
        return label

    def offset(x, y, z):
        tr = gp_Trsf()
        tr.SetTranslation(gp_Vec(x, y, z))
        return TopLoc_Location(tr)

    root = named(tool.NewShape(), "Testaufbau")
    moving = named(tool.NewShape(), "Zylindergruppe")
    base = named(tool.AddShape(BRepPrimAPI_MakeBox(82, 58, 9).Shape()), "Grundplatte")
    cyl = named(tool.AddShape(BRepPrimAPI_MakeCylinder(9, 28).Shape()), "Zylinder")
    tool.AddComponent(root, base, offset(0, 0, 0))
    tool.AddComponent(root, moving, offset(11, 12, 9))
    tool.AddComponent(moving, cyl, offset(7, 5, 0))
    tool.AddComponent(moving, cyl, offset(45, 24, 0))
    tool.UpdateAssemblies()
    writer = STEPCAFControl_Writer()
    if not writer.Transfer(document):
        raise RuntimeError("Test-STEP-Transfer fehlgeschlagen")
    writer.Write(str(filename))


def overlaps_measure(view, x, y):
    return any(item in view.dimension_pick_data for item in view.find_overlapping(x-3, y-3, x+3, y+3))


class Workflow(unittest.TestCase):
    def test_virtual_body_survives_reload_and_exports_without_geometry(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)
            source = path / "Modell.stp"
            fixture(source)
            cad = read_step(source)
            base, hub_part, tool_part = (key for key, row in cad.occurrences.items()
                                         if row["definition"] is not None)
            root = tk.Tk()
            app = Assistant(root, path / "profiles")
            self.addCleanup(app.close)
            app.show_model(cad, source.name)
            self.assertTrue(app.virtual_body_checkbox.instate(["disabled"]))

            app.start_base()
            app.tree.selection_set(base)
            app.select_tree()
            app.guide_button.invoke()
            app.start_joint()
            app.tree.selection_set(hub_part)
            app.select_tree()
            app.guide_button.invoke()
            app.kind.set("Schubgelenk")
            app.put(app.pivot, (0, 0, 0))
            app.put(app.axis, (0, 0, 1))
            app.put(app.limits, (-25, 25, 5))
            app.virtual_body_checkbox.invoke()
            app.save_joint_button.invoke()
            self.assertEqual(app.virtual_bodies, {"body_1"})
            with self.assertRaisesRegex(ValueError, "nachfolgenden Körper"):
                app.export_owners()

            app.start_joint()
            app.tree.selection_set(tool_part)
            app.select_tree()
            app.guide_button.invoke()
            self.assertFalse(app.virtual_body.get())
            app.put(app.pivot, (0, 0, 0))
            app.put(app.axis, (0, 0, 1))
            app.put(app.limits, (-90, 90, 5))
            app.save_joint_button.invoke()
            self.assertEqual(app.moving_parts("body_2"), {hub_part, tool_part})
            app.show_model(cad, source.name)
            app.pick_joint("body_1")
            self.assertTrue(app.virtual_body.get())
            self.assertEqual(app.viewer.owners[hub_part], "body_2")

            bundle = path / "virtuell.zip"
            with (patch("app.filedialog.asksaveasfilename", return_value=str(bundle)),
                  patch.object(app, "start", side_effect=lambda work, done: done(work()))):
                app.export()
            with ZipFile(bundle) as archive:
                manifest = json.loads(archive.read("model.json"))
                self.assertEqual(manifest["virtual_bodies"], ["body_1"])
                self.assertEqual(manifest["owners"][hub_part], "body_2")
                self.assertNotIn("meshes/body_1.stl", archive.namelist())
                robot = ET.fromstring(archive.read("robot.urdf"))
                self.assertEqual(len(robot.find("link[@name='body_1']")), 0)
                self.assertEqual(robot.find("joint[@name='joint_body_1']").get("type"), "prismatic")

            app.learning_mode.set(True)
            app.virtual_body_checkbox.invoke()
            self.assertTrue(app.joint_has_unsaved_changes())
            app.save_joint_button.invoke()
            self.assertEqual(app.export_owners()[hub_part], "body_1")
            app.show_model(cad, source.name)
            self.assertFalse(app.virtual_body.get())

    def test_click_preview_export(self):
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "Baugruppe für Test.stp"
            fixture(source)
            cad = read_step(source)
            cylinders = [key for key, row in cad.occurrences.items()
                         if row["name"] == "Zylinder" and row["definition"] is not None]
            self.assertEqual(len(cylinders), 2)
            self.assertEqual(cad.occurrences[cylinders[0]]["definition"],
                             cad.occurrences[cylinders[1]]["definition"])
            root = tk.Tk()
            app = Assistant(root, Path(directory) / "profiles")
            self.addCleanup(app.close)
            app.show_model(cad, source.name)
            root.update()
            key = cylinders[0]
            app.tree.selection_set(key)
            app.body_name.insert(0, "Welle")
            app.add_body()
            app.viewer.draw()

            for item, (part, face) in reversed(list(app.viewer.pick_data.items())):
                if part == key and face.axis:
                    coords = app.viewer.coords(item)
                    x = round(sum(coords[::2])/3)
                    y = round(sum(coords[1::2])/3)
                    if overlaps_measure(app.viewer, x, y):
                        continue
                    app.viewer.event_generate("<ButtonPress-1>", x=x, y=y)
                    app.viewer.event_generate("<ButtonRelease-1>", x=x, y=y)
                    root.update()
                    if app.selected_axis and app.selected_axis[0] == key:
                        break
            self.assertIsNotNone(app.selected_axis)
            self.assertEqual(app.numbers(app.pivot), (18, 17, 9))
            self.assertEqual(app.numbers(app.axis), (0, 0, 1))
            app.put(app.limits, (-90, 90, 15))
            app.save_joint()
            self.assertIn("Zylinderfläche", app.joints["body_1"].source)
            root.update()
            app.viewer.draw()
            mark, = app.viewer.marks
            self.assertEqual(mark.occurrence, key)
            self.assertTrue(mark.faces)
            self.assertTrue(all((cylinders[1], face) not in app.viewer.face_joints for face in mark.faces))
            app.set_combo(app.child, "base")
            app.load_joint()
            root.update()
            app.viewer.draw()
            for item, (part, face) in reversed(list(app.viewer.pick_data.items())):
                if part != key or id(face) not in mark.faces:
                    continue
                coords = app.viewer.coords(item)
                x = round(sum(coords[::2])/3)
                y = round(sum(coords[1::2])/3)
                if overlaps_measure(app.viewer, x, y):
                    continue
                hit = [i for i in app.viewer.find_overlapping(x, y, x, y)
                       if i in app.viewer.pick_data or i in app.viewer.joint_pick_data]
                if hit and hit[-1] == item:
                    break
            else:
                self.fail("The cylinder must have a visible and clickable triangle")
            app.viewer.event_generate("<ButtonPress-1>", x=x, y=y)
            app.viewer.event_generate("<ButtonRelease-1>", x=x, y=y)
            self.assertEqual(app.choose(app.child), "body_1")
            root.update()
            self.assertTrue(app.joint_window.winfo_viewable())
            app.preview_joint("90")
            moved = pose_point("body_1", app.joints, app.viewer.values, (27, 17, 9))
            self.assertLess(math.dist(moved, (18, 26, 9)), 1e-8)
            app.reset_preview()
            self.assertEqual(app.viewer.values, {})

            package = Path(directory) / "Export.zip"
            with patch("app.filedialog.asksaveasfilename", return_value=str(package)):
                app.export()
            pending = app.job
            pending.result(timeout=20)
            app.job = None
            with ZipFile(package) as archive:
                manifest = json.loads(archive.read("model.json"))
                self.assertEqual(manifest["source_sha256"], hashlib.sha256(source.read_bytes()).hexdigest())
                self.assertEqual(archive.read("source.step"), source.read_bytes())
                self.assertEqual(len(manifest["owners"]), 3)
                self.assertEqual(manifest["owners"][key], "body_1")
                self.assertEqual(manifest["owners"][cylinders[1]], "base")
                robot = ET.fromstring(archive.read("robot.urdf"))
                self.assertEqual(robot.find("joint/origin").get("xyz"), "0.018 0.017 0.009")
                self.assertAlmostEqual(float(robot.find("joint/limit").get("lower")), -math.pi/2)
                stl = archive.read("meshes/body_1.stl")
                count = struct.unpack_from("<I", stl, 80)[0]
                self.assertEqual(len(stl), 84+50*count)
                self.assertGreater(count, 30)

    def test_guided_graphic_roles_chain_and_reload(self):
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "Modell.stp"
            fixture(source)
            cad = read_step(source)
            base, first, second = (key for key, row in cad.occurrences.items()
                                   if row["definition"] is not None)
            root = tk.Tk()
            app = Assistant(root, Path(directory) / "profiles")
            self.addCleanup(app.close)
            app.show_model(cad, source.name)
            root.update()

            def click_part(key, check, cylinder=False):
                app.viewer.draw()
                for item, (part, face) in reversed(list(app.viewer.pick_data.items())):
                    if part == key and (not cylinder or face.axis):
                        coords = app.viewer.coords(item)
                        x, y = round(sum(coords[::2])/3), round(sum(coords[1::2])/3)
                        if overlaps_measure(app.viewer, x, y):
                            continue
                        for event in ("<ButtonPress-1>", "<ButtonRelease-1>"):
                            app.viewer.event_generate(event, x=x, y=y)
                        root.update()
                        if check():
                            return
                self.fail(f"Bauteil {key} konnte nicht angeklickt werden")

            app.start_base()
            root.update()
            self.assertTrue(app.selection_notice.winfo_viewable())
            self.assertEqual(app.guide_button.cget("text"), "Fertig")
            self.assertTrue(app.guide_button.instate(["disabled"]))
            self.assertEqual(app.joint_window.state(), "withdrawn")
            click_part(base, lambda: app.guide_parts == {base})
            app.guide_button.invoke()
            self.assertEqual(app.base_parts, {base})
            self.assertFalse(app.selection_notice.winfo_manager())
            self.assertEqual(app.joint_window.state(), "withdrawn")
            app.start_joint()
            self.assertIn("links im Baugruppenbaum", app.guide_text.get())
            app.group_pick.set(True)
            click_part(first, lambda: app.guide_parts == {first, second})
            app.group_pick.set(False)
            click_part(second, lambda: app.guide_parts == {first})
            click_part(first, lambda: not app.guide_parts)
            click_part(first, lambda: app.guide_parts == {first})
            click_part(second, lambda: app.guide_parts == {first, second})
            click_part(second, lambda: app.guide_parts == {first})
            app.guide_button.invoke()
            self.assertEqual(app.guide_phase, "axis")
            root.update()
            self.assertFalse(app.selection_notice.winfo_manager())
            self.assertTrue(app.joint_window.winfo_viewable())
            self.assertGreater(app.save_joint_button.winfo_rooty(), app.preview.winfo_rooty())
            self.assertIsNone(root.grab_current())
            self.assertIsNone(app.selected_axis)  # box has no mating cylinder
            app.save_joint_button.invoke()
            self.assertNotIn("body_1", app.joints)
            self.assertIn("Achspunkt", app.joint_feedback.cget("text"))
            self.assertTrue(app.axis_details.winfo_manager())
            self.assertTrue(all(entry.instate(["invalid"]) for entry in app.joint_entries.values()))
            click_part(first, lambda: app.selected_axis is not None, cylinder=True)
            self.assertTrue(all(app.joint_entries[str(field)].instate(["!invalid"])
                                for field in app.pivot + app.axis))
            app.preview_joint("5")
            self.assertAlmostEqual(app.viewer.values["body_1"], math.radians(5))
            self.assertNotIn("body_1", app.joints)
            app.reset_preview()
            app.put(app.limits, (1, 60, 0))
            app.save_joint_button.invoke()
            self.assertNotIn("body_1", app.joints)
            self.assertTrue(app.joint_entries[str(app.limits[0])].instate(["invalid"]))
            self.assertTrue(app.joint_entries[str(app.limits[2])].instate(["invalid"]))
            app.put(app.limits, (-60, 60, 15))
            app.save_joint()
            self.assertEqual(app.joints["body_1"].parent, "base")
            self.assertEqual(app.joint_window.state(), "withdrawn")
            app.start_joint()
            self.assertEqual(app.guide_parent, "body_1")
            click_part(second, lambda: app.guide_parts == {second})
            app.guide_button.invoke()
            self.assertEqual(app.viewer.active, {second})
            app.joint_close_button.invoke()
            self.assertEqual(app.joint_window.state(), "withdrawn")
            self.assertEqual(app.owners[second], "base")
            self.assertNotIn("body_2", app.bodies)
            app.start_joint()
            click_part(second, lambda: app.guide_parts == {second})
            app.guide_button.invoke()
            click_part(second, lambda: app.selected_axis is not None, cylinder=True)
            app.kind.set("Schubgelenk")
            app.put(app.limits, (-35, 35, 12))
            app.save_joint()
            self.assertEqual(app.joints["body_2"].parent, "body_1")
            self.assertEqual(app.moving_parts("body_1"), {first, second})
            root.update()

            def start_drag(child, dx, dy=0):
                app.viewer.draw()
                item = next(item for item, key in app.viewer.joint_pick_data.items()
                            if key == child and app.viewer.type(item) == "text")
                x, y = map(round, app.viewer.coords(item))
                app.viewer.event_generate("<ButtonPress-1>", x=x, y=y)
                app.viewer.event_generate("<B1-Motion>", x=x+dx, y=y+dy)
                root.update()
                return x+dx, y+dy

            def end_drag(point):
                app.viewer.event_generate("<ButtonRelease-1>", x=point[0], y=point[1])
                root.update()

            def live_display():
                tick = tk.BooleanVar(master=root)
                root.after(32, tick.set, True)
                root.wait_variable(tick)
                return app.kinematics.display.get("1.0", "end")

            camera_angle = app.viewer.angle
            point = start_drag("body_1", 40)
            self.assertEqual(app.viewer.angle, camera_angle)
            self.assertAlmostEqual(app.viewer.values["body_1"], .5)
            self.assertEqual(app.viewer.active, {first, second})
            self.assertIsNotNone(app.kinematics.window)
            display = live_display()
            self.assertIn("Bewegtes Gelenk · Gelenk 1", display)
            self.assertIn("Sockel → Gelenk 2", display)
            self.assertIn("+28.65°", display)
            end_drag(point)
            self.assertIsNone(app.kinematics.window)
            app.kinematics.show()
            manual = app.kinematics.window
            point = start_drag("body_1", -200)
            end_drag(point)
            self.assertIs(app.kinematics.window, manual)
            self.assertEqual(app.viewer.values["body_1"], app.joints["body_1"].lower)
            self.assertNotEqual(display, live_display())
            end_drag(start_drag("body_2", 0, -30))
            self.assertGreater(app.viewer.values["body_2"], 0)
            self.assertEqual(app.viewer.values["body_1"], app.joints["body_1"].lower)
            self.assertIn("Bewegtes Gelenk · Gelenk 2", live_display())
            app.kinematics.close()
            app.reset_preview()
            self.assertEqual(app.viewer.values, {})
            app.show_model(cad, "Umbenannt.stp")
            self.assertEqual(set(app.joints), {"body_1", "body_2"})
            self.assertEqual(app.owners[second], "body_2")
            self.assertEqual(app.last_body, "body_2")
            self.assertEqual(app.base_parts, {base})
            app.geometry.show()
            root.update()
            text = app.geometry.text.get("1.0", "end")
            self.assertIn("Rechnung · Gelenk 2", text)
            self.assertIn("kein gemeinsames Zylinderpaar", text)
            formulas = app.geometry.images
            self.assertIn(r"Z_{\mathrm{Sockel}}=0{,}000\,\mathrm{mm}", formulas)
            self.assertIn(r"h=9{,}000\,\mathrm{mm}", formulas)
            self.assertTrue(any(r"\left(38{,}000;\,19{,}000;\,0{,}000\right)" in tex for tex in formulas))
            self.assertGreaterEqual(len(app.geometry.text.image_names()), len(formulas))
            app.geometry.close()
            self.assertIsNone(app.geometry.window)

    def test_reset_setup_clears_only_the_current_step_and_its_draft(self):
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "Reset.stp"
            fixture(source)
            cad = read_step(source)
            base, first, second = [key for key, row in cad.occurrences.items() if row["definition"]]
            profiles = source.parent / "profiles"
            saved = {"body_1": Joint("base", "body_1", "revolute", (18, 17, 9), (0, 0, 1),
                                     -1, 1, 1)}
            save_chain(profiles, cad, {"base": "Sockel", "body_1": "Welle"},
                       {base: "base", first: "body_1", second: "base"}, saved, {base}, "body_1")
            other = profiles / ("0" * 64 + ".json")
            other.write_text("anderes Modell", encoding="utf-8")
            root = tk.Tk()
            app = Assistant(root, profiles)
            try:
                self.assertTrue(app.reset_setup_button.instate(["disabled"]))
                app.show_model(cad, source.name)
                self.assertTrue(app.reset_setup_button.instate(["!disabled"]))
                app.start_joint()
                app.tree.selection_set(second)
                app.select_tree()
                app.confirm_guide()
                self.assertEqual(app.guide_phase, "axis")
                app.put(app.pivot, (56, 36, 9))
                app.put(app.axis, (0, 0, 1))
                app.preview_joint("3")
                self.assertIn("body_2", app.viewer.values)

                with patch("app.messagebox.askyesno", return_value=False):
                    app.reset_setup_button.invoke()
                self.assertEqual(app.guide_phase, "axis")
                self.assertEqual(load_chain(profiles, cad)[2], saved)

                with (patch("app.messagebox.askyesno", return_value=True),
                      patch("app.clear_chain", side_effect=PermissionError("Test")),
                      patch("app.messagebox.showerror") as error):
                    app.reset_setup_button.invoke()
                    error.assert_called_once()
                self.assertEqual(app.guide_phase, "axis")
                self.assertEqual(load_chain(profiles, cad)[2], saved)

                with patch("app.messagebox.askyesno", return_value=True):
                    app.reset_setup_button.invoke()
                root.update()
                self.assertIs(app.viewer.model, cad)
                self.assertIsNone(app.guide_phase)
                self.assertIsNone(app.draft_owners)
                self.assertIsNone(app.viewer.axis_overlay)
                self.assertFalse(app.viewer.values or app.viewer.marks or app.viewer.dimensions)
                self.assertEqual(app.bodies, {"base": "Sockel"})
                self.assertEqual(app.owners, dict.fromkeys((base, first, second), "base"))
                self.assertFalse(app.base_parts or app.joints or app.tree.selection())
                self.assertTrue(app.preview.instate(["disabled"]))
                self.assertIsNone(load_chain(profiles, cad))
                self.assertEqual(hashlib.sha256(source.read_bytes()).hexdigest(), cad.sha256)
                self.assertEqual(other.read_text(encoding="utf-8"), "anderes Modell")

                app.show_model(cad, source.name)
                self.assertFalse(app.joints or app.base_parts)
                app.start_base()
                app.tree.selection_set(base)
                app.select_tree()
                app.confirm_guide()
                app.start_joint()
                app.tree.selection_set(first)
                app.select_tree()
                app.confirm_guide()
                self.assertEqual(app.guide_child, "body_1")
            finally:
                app.close()

    def test_learning_mode_checks_manual_axis_without_revealing_or_replacing_it(self):
        source = (Path(__file__).resolve().parents[2] / "docs" / "lehre" / "modelle"
                  / "01-Drehachse.stp")
        cad = read_step(source)
        base, arm = [key for key, row in cad.occurrences.items() if row["definition"]]
        self.assertIsNone(check_study_axis(cad, [], [arm], (0, 0, 0), (0, 0, 1)))
        self.assertFalse(check_study_axis(cad, [base], [arm], (0, 0, 0), (1, 0, 0)))
        self.assertTrue(check_study_axis(cad, [base], [arm], (0, 0, -20), (0, 0, -1)))
        with tempfile.TemporaryDirectory() as directory:
            root = tk.Tk()
            app = Assistant(root, Path(directory))
            try:
                app.show_model(cad, source.name)
                app.learning_toggle.invoke()
                app.start_base()
                app.tree.selection_set(base)
                app.select_tree()
                app.confirm_guide()
                app.start_joint()
                app.tree.selection_set(arm)
                app.select_tree()
                app.confirm_guide()
                self.assertEqual(app.kind.get(), "")
                face = next(face for face in cad.definitions[cad.occurrences[arm]["definition"]] if face.axis)
                app.pick(arm, face)
                self.assertFalse(app.selected_axis or app.options or any(v.get() for v in app.pivot + app.axis))
                root.update()
                self.assertIsNotNone(app.viewer.reference_overlay)
                self.assertIn("Höhe über Sockel 2 mm", app.measure_label.cget("text"))
                app.all_measurements.set(True)
                app.update_geometry_views()
                root.update()
                self.assertIn("Gesamtmaße (ca.)", app.measure_label.cget("text"))
                self.assertIn("Vorzeichen frei wählbar", app.measure_label.cget("text"))

                app.kind.set("Drehgelenk")
                app.put(app.pivot, (10, 0, 2))
                app.put(app.axis, (0, 0, 2))
                app.check_learning()
                self.assertIn("Normiere", app.status.get())
                app.put(app.axis, (0, 0, 1))
                app.check_learning()
                self.assertFalse(app.learning_checked)
                self.assertTrue(app.preview.instate(["disabled"]))
                self.assertIsNone(app.current_axis())
                self.assertIsNone(app.kinematics_state()[2])
                app.put(app.limits, (-30, 30, 5))
                app.save_joint()
                self.assertFalse(app.joints)

                app.put(app.pivot, (0, 0, 12))
                app.direction_picker.set("Senkrecht nach oben (+Z)")
                app.direction_picker.event_generate("<<ComboboxSelected>>")
                app.flip_axis()
                self.assertEqual(app.direction_picker.get(), "Senkrecht nach unten (−Z)")
                app.check_learning()
                self.assertTrue(app.learning_checked)
                self.assertFalse(app.preview.instate(["disabled"]))
                app.pivot[2].set("15")
                self.assertFalse(app.learning_checked)
                self.assertTrue(app.preview.instate(["disabled"]))
                app.check_learning()
                app.save_joint()
                self.assertEqual(app.joints["body_1"].pivot_mm, (0, 0, 15))
                self.assertEqual(app.joints["body_1"].axis, (0, 0, -1))
                self.assertEqual(app.joints["body_1"].source, "Benutzereingabe")
            finally:
                app.close()

    def test_one_geometric_axis_or_manual_selection(self):
        points = ((4, 0, 0), (0, 4, 0), (4, 0, 10))
        face = Face(((0, 0, 0), (0, 0, 1), 4), points, ((0, 1, 2),))
        occurrences = {}
        for key, x, z in (("base", 0, 0), ("shaft", 0, 5),
                          ("separate", 0, 30), ("side", 30, 5), ("other_bore", 30, 0)):
            occurrences[key] = {"definition": 1, "placement_mm": [
                [1, 0, 0, x], [0, 1, 0, 0], [0, 0, 1, z]]}
        cad = SimpleNamespace(occurrences=occurrences, definitions={1: [face]})
        self.assertEqual(suggest_axis(cad, ["base"], ["shaft"]),
                         ("shaft", ((0, 0, 5), (0, 0, 1))))
        self.assertIsNone(suggest_axis(cad, ["base"], ["separate", "side"]))
        self.assertIsNone(suggest_axis(cad, ["base", "other_bore"], ["shaft", "side"]))

    def test_stepped_pair_is_an_option_without_automatic_selection(self):
        points = ((4, 0, 0), (0, 4, 0), (4, 0, 10))
        a = Face(((0, 0, 0), (0, 0, 1), 4), points, ((0, 1, 2),))
        b = Face(((0, 0, 0), (0, 0, -1), 7), points, ((0, 1, 2),))
        occurrences = {
            "parent": {"definition": 1, "placement_mm": [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0]]},
            "child": {"definition": 2, "placement_mm": [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 10.5]]},
        }
        cad = SimpleNamespace(occurrences=occurrences, definitions={1: [a], 2: [b, b]})
        self.assertIsNone(suggest_axis(cad, ["parent"], ["child"]))
        self.assertEqual(axis_options(cad, ["parent"], ["child"]),
                         [("child", ((0, 0, 10.5), (0, 0, -1)), 4)])
        match = explain_axis(cad, ["parent"], ["child"], "child", ((0, 0, 10.5), (0, 0, 1)))
        self.assertTrue(match.relaxed)
        self.assertEqual(match.alignment, 1)
        self.assertEqual(match.offset, 0)
        self.assertEqual(match.overlap, -.5)
        self.assertEqual((match.parent_radius, match.child_radius), (4, 7))

    def test_sockel_height_uses_placed_floor(self):
        part = Face(None, ((0, -2, 0), (1, 3, 0), (0, 5, 3)), ((0, 1, 2),))
        cad = SimpleNamespace(
            occurrences={"stand": {"definition": 1, "placement_mm": [
                [1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 100]]}},
            definitions={1: [part]},
        )
        self.assertEqual(base_floor(cad, {"stand"}), 98)

    def test_annotation_dimensions_and_manual_joint(self):
        joints = {"body_1": Joint("base", "body_1", "revolute", (5, 8, 100),
                                  (0, 0, 1), -1, 1, 1)}
        axis = AxisView("body_1", "body_2", (25, -2, 107), (0, 0, 1), None, True)
        measures = dimensions(axis, -3, joints)
        self.assertEqual([(m.name, m.value) for m in measures],
                         [("H", 110), ("ΔX", 20), ("ΔY", -10), ("ΔZ", 7)])
        self.assertEqual(measures[0].start, (25, -2, -3))
        self.assertEqual([m.end for m in measures[1:]], [(25, 8, 100), (25, -2, 100), axis.point])
        absolute = {m.name: m for m in dimensions(axis, -3, joints, complete=True)}
        self.assertEqual((absolute["Punkt X"].start, absolute["Punkt X"].end,
                          absolute["Punkt X"].value), ((0, 0, 0), (25, 0, 0), 25))
        self.assertEqual([m.name for m in dimensions(replace(axis, parent="base"), -3, {})],
                         ["H", "ΔX", "ΔY"])
        fixed = Joint("body_1", "body_2", "fixed", (0, 0, 0), (0, 0, 1))
        mark, = joint_marks(SimpleNamespace(occurrences={}), joints | {"body_2": fixed}, {})
        self.assertEqual((mark.child, mark.point, mark.frame, mark.faces),
                         ("body_1", (5, 8, 100), "base", ()))

    def test_closed_chain_and_prismatic_motion(self):
        first = Joint("arm", "slide", "prismatic", (0, 0, 0), (0, 0, 1), -5, 10, 1)
        second = Joint("slide", "arm", "fixed", (0, 0, 0), (0, 0, 1))
        bodies = {"base", "arm", "slide"}
        with self.assertRaisesRegex(ValueError, "Geschlossene"):
            validate(bodies, {b: b for b in bodies}, bodies, {"slide": first, "arm": second})
        self.assertEqual(pose_point("slide", {"slide": first}, {"slide": 4}, (5, 6, 7)),
                         (5, 6, 11))

    def test_nested_rotation_translation_and_fixed_attachment(self):
        joints = {
            "arm": Joint("base", "arm", "revolute", (10, 20, 0), (0, 0, 1), -2, 2, 1),
            "slide": Joint("arm", "slide", "prismatic", (20, 20, 0), (1, 0, 0), -3, 6, 2),
            "tool": Joint("slide", "tool", "fixed", (25, 20, 0), (0, 0, 1)),
        }
        point = (25, 20, 2)
        values = {"arm": math.pi / 2, "slide": 5}
        self.assertTrue(math.dist(pose_point("tool", joints, values, point), (10, 40, 2)) < 1e-8)
        self.assertEqual(pose_point("base", joints, values, point), point)
        self.assertEqual(pose_point("tool", joints, {}, point), point)

    def test_live_kinematics_match_pose_and_jacobian(self):
        joints = {
            "body_1": Joint("base", "body_1", "revolute", (5, 0, 20), (0, 0, 1)),
            "body_2": Joint("body_1", "body_2", "revolute", (95, 0, 35), (1, 0, 0)),
            "body_3": Joint("body_2", "body_3", "prismatic", (95, 30, 50), (0, 1, 0)),
            "body_4": Joint("body_3", "body_4", "fixed", (105, 45, 55), (0, 0, 1)),
            "body_5": Joint("base", "body_5", "prismatic", (0, 0, 0), (0, 0, 1)),
        }
        values = {"body_1": .39, "body_2": -.5, "body_3": 8, "body_5": 12}
        target = "body_4"
        matrices, jacobian = transforms_and_jacobian(joints, values, target)
        product = matrices["body_1"] @ matrices["body_2"] @ matrices["body_3"] @ matrices[target]
        point = joints[target].pivot_mm
        self.assertLess(math.dist(product[:3, 3], pose_point(target, joints, values, point)), 1e-9)
        world = world_transforms(joints, matrices, "body_2")
        self.assertEqual(tuple(world), ("body_2", "body_3", "body_4"))
        self.assertLess(math.dist(world[target][:3, 3], pose_point(target, joints, values, point)), 1e-9)
        self.assertEqual(tuple(jacobian), ("body_1", "body_2", "body_3"))
        self.assertEqual(jacobian["body_1"][3:], (0, 0, 1))
        self.assertEqual(jacobian["body_3"][3:], (0, 0, 0))
        for key, column in jacobian.items():
            eps = 1e-4
            plus = pose_point(target, joints, values | {key: values[key]+eps}, point)
            minus = pose_point(target, joints, values | {key: values[key]-eps}, point)
            finite_difference = tuple((p-m)/(2*eps) for p, m in zip(plus, minus))
            self.assertLess(math.dist(column[:3], finite_difference), 1e-6)
        self.assertIsNone(transforms_and_jacobian({target: joints[target]}, values, target)[1])

    def test_invalid_motion_inputs_are_rejected(self):
        bodies = {"base", "arm"}
        owners = {"stand": "base", "link": "arm"}
        joint = Joint("base", "arm", "revolute", (0, 0, 0), (0, 0, 1), -1, 1, .5)
        invalid = {
            "zero axis": {"axis": (0, 0, 0)},
            "nonfinite pivot": {"pivot_mm": (0, 0, math.nan)},
            "zero outside range": {"lower": .5},
            "reversed limits": {"upper": -2},
            "zero speed": {"speed": 0},
            "missing parent": {"parent": "unknown"},
        }
        for name, changes in invalid.items():
            with self.subTest(name=name), self.assertRaises(ValueError):
                validate(bodies, owners, owners, {"arm": replace(joint, **changes)})

    def test_profile_requires_same_step_and_occurrence_layout(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            source = root / "Modell.stp"
            fixture(source)
            cad = read_step(source)
            leaves = [key for key, row in cad.occurrences.items() if row["definition"]]
            save_chain(root, cad, {"base": "Sockel"}, dict.fromkeys(leaves, "base"),
                       {}, {leaves[0]}, "base")
            source.write_bytes(source.read_bytes() + b"\n")
            changed_source = read_step(source)
            self.assertIsNone(load_chain(root, changed_source))
            incorrect_placements = {**cad.occurrences, leaves[0]: {
                **cad.occurrences[leaves[0]],
                "placement_mm": [[1., 0., 0., 42.], [0., 1., 0., 0.], [0., 0., 1., 0.]],
            }}
            with self.assertRaisesRegex(ValueError, "passt nicht"):
                load_chain(root, replace(cad, occurrences=incorrect_placements))
            self.assertEqual(load_chain(root, cad)[3], {leaves[0]})

    def test_export_keeps_previous_bundle_after_a_failed_write(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            source = root / "Modell.stp"
            fixture(source)
            cad = read_step(source)
            bodies = {"base": "Sockel"}
            owners = {key: "base" for key, row in cad.occurrences.items()
                      if row["definition"] is not None}
            bundle = root / "Export.zip"
            export_bundle(bundle, cad, bodies, owners, {})
            previous = bundle.read_bytes()
            missing_mesh = replace(cad, unmeshed={next(iter(cad.definitions)): [2.5]})
            with self.assertRaisesRegex(ValueError, "CAD-Fläche ohne Netz"):
                export_bundle(bundle, missing_mesh, bodies, owners, {})
            with patch("model.stl", side_effect=OSError("Test: Schreibfehler")):
                with self.assertRaisesRegex(OSError, "Schreibfehler"):
                    export_bundle(bundle, cad, bodies, owners, {})
            self.assertEqual(bundle.read_bytes(), previous)
            self.assertEqual({file.name for file in root.iterdir()}, {source.name, bundle.name})

    def test_corrupt_step_is_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "Kaputt.stp"
            original = b"ISO-10303-21;\nHEADER;\n"
            source.write_bytes(original)
            with self.assertRaisesRegex(ValueError, "STEP-Datei"):
                read_step(source)
            self.assertEqual(source.read_bytes(), original)

    def test_touchpad_navigation_keeps_drag_separate_from_selection(self):
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "Navigation.stp"
            fixture(source)
            root = tk.Tk()
            root.geometry("680x480")
            self.addCleanup(root.destroy)
            selected = []
            view = Viewer(root, lambda *args, **kwargs: selected.append((args, kwargs)))
            self.addCleanup(view.stop_draw)
            view.pack(fill="both", expand=True)
            view.load(read_step(source))
            root.update()
            view.draw()
            self.assertEqual(len(view.overall_dimensions), 3)
            self.assertGreaterEqual(sum(view.type(item) == "line" for item in view.find_withtag("dimension")), 9)
            mesh = view.find_withtag("mesh")
            item = next(iter(view.pick_data))
            before = view.itemcget(item, "fill")
            view.active = {view.pick_data[item][0]}
            with patch.object(view, "draw_mesh", wraps=view.draw_mesh) as rebuild:
                view.draw()
                rebuild.assert_not_called()
            self.assertEqual(view.find_withtag("mesh"), mesh)
            self.assertNotEqual(view.itemcget(item, "fill"), before)
            for candidate in reversed(view.pick_data):
                coords = view.coords(candidate)
                x, y = round(sum(coords[::2])/3), round(sum(coords[1::2])/3)
                if not overlaps_measure(view, x+2, y+1):
                    break
            else:
                self.fail("Kein anklickbares Bauteil neben den Maßlinien")

            view.event_generate("<ButtonPress-1>", x=x, y=y)
            self.assertFalse(selected)
            view.event_generate("<B1-Motion>", x=x+2, y=y+1)
            view.event_generate("<ButtonRelease-1>", x=x+2, y=y+1)
            self.assertEqual(len(selected), 1)
            self.assertEqual(view.angle, DEFAULT_ANGLE)

            view.event_generate("<ButtonPress-1>", x=x, y=y)
            view.event_generate("<B1-Motion>", x=x+30, y=y+8)
            self.assertTrue(view.interacting)
            view.event_generate("<ButtonRelease-1>", x=x+30, y=y+8)
            self.assertNotEqual(view.angle, DEFAULT_ANGLE)
            self.assertTrue(view.interacting)
            idle = tk.BooleanVar(value=False)
            root.after(IDLE_DETAIL_MS + 50, lambda: idle.set(True))
            root.wait_variable(idle)
            self.assertFalse(view.interacting)
            self.assertEqual(len(selected), 1)

            yaw_pitch = view.angle
            view.event_generate("<ButtonPress-1>", x=x, y=y, state=1)
            view.event_generate("<B1-Motion>", x=x+24, y=y-10, state=0x0101)
            view.event_generate("<ButtonRelease-1>", x=x+24, y=y-10, state=1)
            self.assertEqual(view.angle, yaw_pitch)
            self.assertEqual(view.offset, (24, -10))

            anchor = (150, 180)
            center = (view.winfo_width()/2, view.winfo_height()/2)
            before = tuple((p-c-o)/view.zoom for p, c, o in zip(anchor, center, view.offset))
            view.event_generate("<MouseWheel>", x=anchor[0], y=anchor[1], delta=30)
            after = tuple((p-c-o)/view.zoom for p, c, o in zip(anchor, center, view.offset))
            self.assertAlmostEqual(view.zoom, 1.15**.25)
            self.assertLess(math.dist(before, after), 1e-8)
            view.fit()
            self.assertEqual((view.zoom, view.offset, view.angle), (1, (0, 0), DEFAULT_ANGLE))

    def test_dimension_click_focuses_and_restores_view(self):
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "Massfokus.stp"
            fixture(source)
            root = tk.Tk()
            root.geometry("680x480")
            self.addCleanup(root.destroy)
            view = Viewer(root, lambda *_: self.fail("Maßklick wählt ein Bauteil"))
            self.addCleanup(view.stop_draw)
            view.pack(fill="both", expand=True)
            view.load(read_step(source))
            root.update()
            view.pan_by(13, -7)
            before = view.angle, view.zoom, view.offset

            def click_dimension():
                view.draw()
                item = next(item for item, measure in view.dimension_pick_data.items()
                            if measure.name == "Gesamt X" and view.type(item) == "text")
                x, y = map(round, view.coords(item))
                view.event_generate("<ButtonPress-1>", x=x, y=y)
                view.event_generate("<ButtonRelease-1>", x=x, y=y)

            click_dimension()
            self.assertEqual(view.focused_dimension.name, "Gesamt X")
            self.assertNotEqual((view.angle, view.zoom, view.offset), before)
            view.draw()
            self.assertEqual(set(view.dimension_pick_data.values()), {view.focused_dimension})
            click_dimension()
            self.assertIsNone(view.focused_dimension)
            self.assertEqual((view.angle, view.zoom, view.offset), before)


if __name__ == "__main__":
    if len(sys.argv) == 3 and sys.argv[1] == "--fixture":
        fixture(Path(sys.argv[2]))
    else:
        unittest.main()

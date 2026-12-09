"""Capture importer rendering and actual error dialogs for an existing STEP corpus."""

import argparse
import json
from pathlib import Path
import tempfile
import time
import tkinter as tk
from tkinter import messagebox
from unittest.mock import patch

import numpy as np
from PIL import Image, ImageDraw, ImageGrab

from app import Assistant
from model import Joint
from stress_steps import MODEL_COUNT, NEGATIVE_COUNT


def require(condition, message):
    if not condition:
        raise AssertionError(message)


def settle(app):
    deadline = time.monotonic() + 60
    while app.job is not None and time.monotonic() < deadline:
        app.root.update()
        time.sleep(.005)
    require(app.job is None, "Dateivorgang dauert länger als 60 Sekunden.")
    app.root.update()
    app.viewer.draw()
    app.root.update()


def screenshot(widget):
    widget.update_idletasks()
    x, y = widget.winfo_rootx(), widget.winfo_rooty()
    return ImageGrab.grab((x, y, x + widget.winfo_width(), y + widget.winfo_height()))


def model_pixels(image):
    pixels = np.asarray(image.convert("RGB")).astype(int)
    mask = ((pixels[:, :, 2] > pixels[:, :, 0] + 20) &
            (pixels[:, :, 1] > pixels[:, :, 0] + 15) &
            (pixels[:, :, 1] - pixels[:, :, 0] >
             1.7 * (pixels[:, :, 2] - pixels[:, :, 1])) &
            (pixels[:, :, 1] - pixels[:, :, 0] <
             3.0 * (pixels[:, :, 2] - pixels[:, :, 1])) &
            (pixels[:, :, 2] < 210))
    rows, columns = np.where(mask)
    require(len(rows) >= 70, f"Zu wenig sichtbare Körperpixel ({len(rows)}).")
    bounds = (int(columns.min()), int(rows.min()), int(columns.max()), int(rows.max()))
    return len(rows), bounds


def image_difference(first, second):
    return int(np.count_nonzero(np.any(np.asarray(first) != np.asarray(second), axis=2)))


def configure_motion(app, number):
    rows = {row["name"]: (key, row) for key, row in app.cad.occurrences.items()
            if row["definition"] is not None and row["name"].startswith("Teil_")}
    app.bodies = {"base": "Basis"}
    app.owners = dict.fromkeys(app.owners, "base")
    app.joints = {}
    for index in range(1, len(rows)):
        key, row = rows[f"Teil_{index}"]
        body = f"arm_{index}"
        app.bodies[body] = f"Arm {index}"
        app.owners[key] = body
        parent = "base" if index == 1 or (number > 20 and number % 2 and index % 2 == 0) else f"arm_{index - 1}"
        slide = (number + index) % 3 == 0
        pivot = tuple(axis[3] for axis in row["placement_mm"])
        app.joints[body] = Joint(parent, body, "prismatic" if slide else "revolute", pivot,
                                 (1, 0, 0) if slide else (0, 0, 1),
                                 -20 if slide else -1, 20 if slide else 1, 1)
    app.update_bodies()
    app.viewer.joints = app.joints
    app.viewer.values = {}
    app.viewer.draw()
    app.root.update()
    return rows["Teil_1"][0]


def contact_sheet(output, mode, records):
    for page, offset in enumerate(range(0, len(records), 20), 1):
        selected = records[offset:offset + 20]
        sheet = Image.new("RGB", (5 * 320, 4 * 246), "#ffffff")
        draw = ImageDraw.Draw(sheet)
        for index, record in enumerate(selected):
            path = output / record[mode]
            tile = Image.open(path).convert("RGB")
            tile.thumbnail((316, 220))
            x, y = index % 5 * 320, index // 5 * 246
            sheet.paste(tile, (x + (320 - tile.width) // 2, y + 22))
            draw.text((x + 5, y + 4), record["file"], fill="black")
        sheet.save(output / f"importer-{mode}-{page:02}.png")


def check_valid(app, source, output):
    number = int(source.stem.split("-")[-1])
    errors = []
    with patch("app.filedialog.askopenfilename", return_value=str(source)), \
            patch("app.messagebox.showerror", side_effect=lambda *a, **k: errors.append(str(a))):
        app.open_button.invoke()
        settle(app)
    require(not errors and app.cad is not None, f"Importfehler {errors}.")
    require(app.viewer.gl is not None, f"OpenGL fehlt: {app.status.get()}.")
    require(set(app.viewer.gl.objects) == set(app.owners), "OpenGL-Vorkommen unvollständig.")
    require(len(app.viewer.overall_dimensions) == 3, "Gesamtmaße fehlen.")
    key = configure_motion(app, number)
    native = screenshot(app.viewer)
    native_count, native_bounds = model_pixels(native)
    projected = [app.viewer.gl.camera_point(point)
                 for key, triangles in app.viewer.faces for face, *points in triangles
                 for point in points]
    geometry_bounds = (min(point[0] for point in projected), min(point[1] for point in projected),
                       max(point[0] for point in projected), max(point[1] for point in projected))
    geometry_clipped = (geometry_bounds[0] < 0 or geometry_bounds[1] < 0 or
                        geometry_bounds[2] >= native.width or geometry_bounds[3] >= native.height)
    clipped_labels = []
    for item in app.viewer.find_all():
        if app.viewer.type(item) != "text":
            continue
        text = app.viewer.itemcget(item, "text")
        bounds = app.viewer.bbox(item)
        if text.startswith("Gesamt") and (bounds[0] < 0 or bounds[1] < 0 or
                bounds[2] > native.width or bounds[3] > native.height):
            clipped_labels.append({"text": text, "bounds": bounds})
    record = {"file": source.name, "status": "Bestanden", "native_pixels": native_count,
              "native_bounds": native_bounds, "parts": len(app.owners),
              "device": app.viewer.gl.device, "native": f"einzelbilder/{source.stem}-opengl.png",
              "canvas": f"einzelbilder/{source.stem}-canvas.png",
              "motion": f"einzelbilder/{source.stem}-bewegung.png"}
    record["clipped_dimension_labels"] = clipped_labels
    record["projected_geometry_bounds"] = geometry_bounds
    record["geometry_clipped"] = geometry_clipped
    if geometry_clipped:
        record["status"] = "Fehler"
        record["error"] = f"Modellgeometrie am Ansichtsrand abgeschnitten {geometry_bounds}."
    native.save(output / record["native"])
    original_angle = app.viewer.angle
    app.viewer.angle = (original_angle[0] + .55, original_angle[1] + .15)
    app.viewer.draw()
    app.root.update()
    rotated = screenshot(app.viewer)
    record["changed_rotation_pixels"] = image_difference(native, rotated)
    require(record["changed_rotation_pixels"] > 30, "Drehen verändert das Bild nicht.")
    app.viewer.angle = original_angle
    app.viewer.draw()
    app.root.update()
    app.root.title(f"Grafikprüfung {source.name}")
    if number in {1, 51, 100}:
        screenshot(app.root).save(output / f"importer-{source.stem}-fenster.png")
    app.tree.selection_set(key)
    app.select_tree()
    app.viewer.draw()
    app.root.update()
    selected = screenshot(app.viewer)
    require(image_difference(native, selected) > 20, "Auswahl verändert das sichtbare Bild nicht.")
    app.viewer.active = set()
    app.viewer.values = {"arm_1": 15 if app.joints["arm_1"].kind == "prismatic" else .65}
    app.viewer.draw()
    app.root.update()
    motion = screenshot(app.viewer)
    moved = image_difference(native, motion)
    require(moved > 30, f"Bewegung verändert zu wenig Bildpunkte ({moved}).")
    motion.save(output / record["motion"])
    record["changed_motion_pixels"] = moved
    app.viewer.values = {}
    app.opengl.set(False)
    app.toggle_opengl()
    app.viewer.draw()
    app.root.update()
    canvas = screenshot(app.viewer)
    count, bounds = model_pixels(canvas)
    require(set(key for key, face in app.viewer.pick_data.values()) == set(app.owners),
            "Canvas-Vorkommen unvollständig.")
    canvas.save(output / record["canvas"])
    record.update(canvas_pixels=count, canvas_bounds=bounds)
    app.opengl.set(True)
    app.toggle_opengl()
    app.root.update()
    return record


def check_invalid(app, source, output):
    dialogs = []
    showerror = messagebox.showerror

    def visible_error(title, text, **kwargs):
        deadline = time.monotonic() + 5

        def close_dialog():
            dialog = ".__tk__messagebox"
            if not app.root.tk.call("winfo", "exists", dialog):
                if time.monotonic() >= deadline:
                    dialogs.append({"title": title, "text": text, "visible": False})
                    app.root.tk.call("set", "::tk::Priv(button)", "ok")
                    return
                app.root.after(40, close_dialog)
                return
            try:
                app.root.update_idletasks()
                image = screenshot(app.root)
                image.save(output / "einzelbilder" / f"{source.stem}-fehlermeldung.png")
                dialogs.append({"title": title, "text": text, "visible": True})
            finally:
                app.root.tk.call(f"{dialog}.ok", "invoke")
        app.root.after(100, close_dialog)
        return showerror(title, text, **kwargs)

    before = app.cad
    with patch("app.filedialog.askopenfilename", return_value=str(source)), \
            patch("app.messagebox.showerror", side_effect=visible_error):
        app.open_button.invoke()
        settle(app)
    require(len(dialogs) == 1, f"Erwartet wurde ein sichtbarer Fehlerdialog, erhalten {dialogs}.")
    require(dialogs[0]["visible"], "Der Fehlerdialog erschien innerhalb von fünf Sekunden nicht.")
    require(app.cad is before, "Fehlgeschlagener Import verändert das vorhandene Modell.")
    require("nicht vollständig gelesen" in dialogs[0]["text"], "Fehlermeldung ist unerwartet.")
    return {"file": source.name, "status": "Erwartet abgelehnt", "dialog": dialogs[0],
            "error_image": f"einzelbilder/{source.stem}-fehlermeldung.png"}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("corpus", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    sources = sorted(args.corpus.glob("*.stp"))
    expected_names = {f"stress-{number:03}.stp"
                      for number in range(1, MODEL_COUNT + NEGATIVE_COUNT + 1)}
    actual_names = {source.name for source in sources}
    if actual_names != expected_names:
        parser.error(f"Der Testbestand muss alle {len(expected_names)} erwarteten STEP-Dateien enthalten. "
                     f"Fehlend: {sorted(expected_names - actual_names)}. "
                     f"Unerwartet: {sorted(actual_names - expected_names)}.")
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output / "einzelbilder").mkdir(exist_ok=True)
    records = []
    with tempfile.TemporaryDirectory() as profiles:
        app = Assistant(tk.Tk(), Path(profiles), use_opengl=True)
        app.root.geometry("1400x900+0+0")
        app.root.update()
        try:
            for source in sources:
                started = time.monotonic()
                try:
                    result = (check_valid(app, source, args.output) if int(source.stem[-3:]) <= MODEL_COUNT
                              else check_invalid(app, source, args.output))
                except Exception as exc:
                    result = {"file": source.name, "status": "Fehler", "error": f"{type(exc).__name__}: {exc}"}
                result["seconds"] = round(time.monotonic() - started, 3)
                records.append(result)
                (args.output / "importer-results.json").write_text(json.dumps(records, ensure_ascii=False, indent=2))
                print(source.name, result["status"], result.get("error", ""), flush=True)
        finally:
            app.close()
    valid = [record for record in records if all(mode in record for mode in ("native", "canvas", "motion"))]
    for mode in ("native", "canvas", "motion"):
        contact_sheet(args.output, mode, valid)
    return int(any(record["status"] == "Fehler" for record in records))


if __name__ == "__main__":
    raise SystemExit(main())

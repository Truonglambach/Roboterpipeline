"""Standalone Variant B STEP joint editor."""
from concurrent.futures import ThreadPoolExecutor
import math
from pathlib import Path
import sys
import tkinter as tk
from tkinter import filedialog, messagebox, simpledialog, ttk

from cad import read_step
from geometry import (AxisView, GeometryInspector, cad_measurements, diameter_dimension, dimensions,
                      joint_marks, readable_mm, source_occurrence)
from guide import (axis_options, axis_values, check_study_axis, clear_chain, load_chain,
                   project_directory, save_chain, same_axis, suggest_axis, validate_chain)
from kinematics import KinematicsWindow
from model import Joint, bearing_pairs, export_bundle, leaves, normalize, validate
from ros_export import command_stem, start as start_ros_export, stop as stop_ros_export, suggested_name
from view import Viewer, prepare_view


KINDS = {"Drehgelenk": "revolute", "Schubgelenk": "prismatic", "Starr": "fixed"}
SELECTION_PHASES = {"base", "parent", "child"}
DIRECTIONS = {
    "Senkrecht nach oben (+Z)": (0, 0, 1), "Senkrecht nach unten (−Z)": (0, 0, -1),
    "Waagerecht +X": (1, 0, 0), "Waagerecht −X": (-1, 0, 0),
    "Waagerecht +Y": (0, 1, 0), "Waagerecht −Y": (0, -1, 0),
}


class RosStartDialog(simpledialog.Dialog):
    def __init__(self, parent, summary, initial_name):
        self.summary = summary
        self.name = tk.StringVar(master=parent, value=initial_name)
        self.command = tk.StringVar(master=parent)
        super().__init__(parent, "Modell nach ROS 2 exportieren")

    def body(self, frame):
        ttk.Label(frame, text=self.summary, wraplength=480).pack(anchor="w", pady=(0, 12))
        ttk.Label(frame, text="Wie soll dieses Modell später mit ROS 2 gestartet werden?").pack(anchor="w")
        ttk.Label(frame, text="Startname (z. B. kr16)").pack(anchor="w", pady=(6, 0))
        name = ttk.Entry(frame, textvariable=self.name, width=58)
        name.pack(fill="x", pady=(4, 8))
        name.selection_range(0, "end")
        ttk.Label(frame, text="Startbefehl im ROS-Terminal").pack(anchor="w")
        ttk.Entry(frame, textvariable=self.command, state="readonly").pack(fill="x", pady=(4, 8))
        ttk.Label(frame, wraplength=480, text=(
            "Die App registriert den Befehl beim erfolgreichen Export und kopiert ihn in die "
            "Zwischenablage. Verwende ihn in einem Terminal mit geladenem ROS-Workspace. "
            "Bei einem Namenskonflikt erhält das Modell einen freien Namen."
        )).pack(anchor="w")
        return name

    def buttonbox(self):
        buttons = ttk.Frame(self, padding=(5, 0, 5, 8))
        self.continue_button = ttk.Button(buttons, text="Weiter", command=self.ok)
        self.continue_button.pack(side="right")
        ttk.Button(buttons, text="Abbrechen", command=self.cancel).pack(side="right", padx=(0, 8))
        buttons.pack(fill="x")
        self.bind("<Return>", self.ok)
        self.bind("<Escape>", self.cancel)
        self.name_trace = self.name.trace_add("write", self.update_command)
        self.update_command()

    def update_command(self, *_):
        label = self.name.get().strip()
        self.command.set(f"ros2 {command_stem(label)}.step" if label else "")
        self.continue_button.state(["!disabled" if label else "disabled"])

    def validate(self):
        return bool(self.name.get().strip())

    def apply(self):
        self.result = command_stem(self.name.get())

    def destroy(self):
        self.name.trace_remove("write", self.name_trace)
        super().destroy()


class Assistant:
    def __init__(self, root, chain_directory=None, use_opengl=False):
        self.root = root
        self.cad = None
        self.step_filename = ""
        self.ros_session = None
        self.ros_session_id = None
        self.ros_export_names = {}
        self.ros_collision_exceptions = {}
        self.bodies = {"base": "Basis / Umgebung"}
        self.owners, self.joints = {}, {}
        self.virtual_bodies = set()
        self.selected_axis = None
        self.learning_mode = tk.BooleanVar(value=False)
        self.learning_checked = False
        self.cad_reference = None
        self.study_candidates = []
        self.next_body = 1
        self.chain_directory = chain_directory or project_directory()
        self.base_parts = set()
        self.last_body = "base"
        self.guide_phase = None
        self.guide_parts = set()
        self.guide_parent = None
        self.guide_child = None
        self.draft_owners = None
        self.worker = ThreadPoolExecutor(max_workers=1)
        self.job = None
        self.poll_id = None
        self.geometry = GeometryInspector(root, self.geometry_report)
        self.kinematics = KinematicsWindow(root, self.kinematics_state)
        self.annotation_job = None
        self.mark_key = None
        root.title("Roboter-Import · Klickassistent")
        root.geometry("1310x800")
        root.minsize(960, 670)

        bar = ttk.Frame(root, padding=12)
        bar.pack(fill="x")
        ttk.Label(bar, text="Roboter-Import", font=("Segoe UI", 18, "bold")).pack(side="left")
        self.open_button = ttk.Button(bar, text="STEP öffnen …", command=self.open_step)
        self.open_button.pack(side="left", padx=(18, 8))
        self.export_button = ttk.Button(bar, text="Modellpaket exportieren …", command=self.export)
        self.export_button.pack(side="left")
        self.ros_export_button = ttk.Button(bar, text="Modell nach ROS 2 exportieren", command=self.export_ros)
        self.ros_export_button.pack(side="left", padx=(8, 0))
        self.ros_stop_button = ttk.Button(bar, text="ROS 2 stoppen", command=self.stop_ros, state="disabled")
        self.ros_stop_button.pack(side="left", padx=(8, 0))
        ttk.Button(bar, text="Geometrie & Rechnung", command=self.geometry.show).pack(
            side="left", padx=(8, 0))
        ttk.Button(bar, text="Kinematik live", command=self.kinematics.show).pack(side="left", padx=(10, 0))
        self.opengl = tk.BooleanVar(value=use_opengl)
        ttk.Checkbutton(bar, text="OpenGL", variable=self.opengl, command=self.toggle_opengl).pack(
            side="left", padx=(10, 0))

        self.panes = ttk.Panedwindow(root, orient="horizontal")
        self.panes.pack(fill="both", expand=True, padx=12)
        assembly = ttk.Frame(self.panes, padding=(0, 0, 7, 0))
        pane_view = ttk.Frame(self.panes)
        self.panes.add(assembly, weight=2)
        self.panes.add(pane_view, weight=5)

        guide_bar = ttk.Frame(pane_view)
        guide_bar.pack(fill="x", pady=(0, 6))
        ttk.Button(guide_bar, text="Sockel festlegen", command=self.start_base).pack(side="left")
        ttk.Button(guide_bar, text="Gelenk hinzufügen", command=self.start_joint).pack(side="left", padx=5)
        self.group_pick = tk.BooleanVar()
        ttk.Checkbutton(guide_bar, text="Unterbaugruppe wählen",
                        variable=self.group_pick).pack(side="left")
        guide_area = ttk.Frame(pane_view)
        guide_area.pack(fill="x", pady=(0, 6))
        self.guide_text = tk.StringVar()
        self.guide_hint = ttk.Label(guide_area, textvariable=self.guide_text, wraplength=465)
        self.guide_hint.pack(anchor="w")

        self.selection_notice = tk.Frame(guide_area, background="#e8f2ff", padx=12, pady=10,
                                         highlightbackground="#82a8d1", highlightthickness=1)
        notice_text = tk.Frame(self.selection_notice, background="#e8f2ff")
        style = ttk.Style(root)
        style.configure("SelectionDone.TButton", font=("Segoe UI", 13, "bold"), padding=(20, 10))
        style.map("Joint.TEntry", fieldbackground=[("invalid", "#ffe4da")],
                  foreground=[("invalid", "#9d2715")])
        style.map("Joint.TCombobox", fieldbackground=[("invalid", "#ffe4da")],
                  foreground=[("invalid", "#9d2715")])
        self.guide_button = ttk.Button(self.selection_notice, text="Fertig",
                                       style="SelectionDone.TButton", command=self.confirm_guide)
        self.guide_button.pack(side="right", padx=(12, 0))
        notice_text.pack(side="left", fill="both", expand=True)
        self.selection_title = tk.StringVar()
        tk.Label(notice_text, textvariable=self.selection_title, font=("Segoe UI", 11, "bold"),
                 background="#e8f2ff", foreground="#123754", anchor="w").pack(fill="x")
        selection_text = tk.Label(notice_text, textvariable=self.guide_text, justify="left", wraplength=320,
                                  background="#e8f2ff", foreground="#123754", anchor="w")
        selection_text.pack(fill="x")
        selection_text.bind("<Configure>", lambda event: selection_text.configure(
            wraplength=event.width))
        guide_actions = tk.Frame(notice_text, background="#e8f2ff")
        guide_actions.pack(anchor="w", pady=(6, 0))
        ttk.Button(guide_actions, text="Abbrechen", command=self.cancel_guide).pack(side="left")
        self.guide_reparent = ttk.Button(guide_actions, text="Ausgangspunkt anklicken",
                                         command=self.pick_parent)
        self.measure_frame = ttk.Labelframe(pane_view, text="Maße aus der STEP-Datei", padding=6)
        measure_controls = ttk.Frame(self.measure_frame)
        measure_controls.pack(fill="x")
        self.all_measurements = tk.BooleanVar(value=False)
        ttk.Checkbutton(measure_controls, text="Alle CAD-Maße", variable=self.all_measurements,
                        command=self.update_geometry_views).pack(side="left")
        self.measure_choice = ttk.Combobox(measure_controls, state="readonly", width=27)
        self.measure_choice.bind("<<ComboboxSelected>>", self.select_study_candidate)
        self.measure_label = ttk.Label(self.measure_frame, justify="left")
        self.measure_label.pack(fill="x")
        self.measure_label.bind("<Configure>", lambda event: self.measure_label.configure(
            wraplength=max(100, event.width-6)))

        ttk.Label(assembly, text="Baugruppe").pack(anchor="w", pady=(0, 6))
        tree_frame = ttk.Frame(assembly)
        tree_frame.pack(fill="both", expand=True)
        self.tree = ttk.Treeview(tree_frame, columns=("owner",), selectmode="extended")
        self.tree.heading("#0", text="Komponente")
        self.tree.heading("owner", text="Körper")
        self.tree.column("#0", width=185)
        self.tree.column("owner", width=102)
        yscroll = ttk.Scrollbar(tree_frame, orient="vertical", command=self.tree.yview)
        self.tree.configure(yscrollcommand=yscroll.set)
        self.tree.pack(side="left", fill="both", expand=True)
        yscroll.pack(side="right", fill="y")
        self.tree.bind("<<TreeviewSelect>>", self.select_tree)
        self.tree.bind("<Double-Button-1>", self.open_joint_from_tree)
        assignment = ttk.Labelframe(assembly, text="Bauteile manuell zuordnen", padding=5)
        ttk.Label(assignment, text="Name des neuen Körpers").pack(anchor="w")
        self.body_name = ttk.Entry(assignment)
        self.body_name.pack(fill="x", pady=(0, 4))
        ttk.Button(assignment, text="Aus Auswahl neuen Körper bilden",
                   command=self.add_body).pack(fill="x")
        self.assign_body = ttk.Combobox(assignment, state="readonly")
        self.assign_body.pack(fill="x", pady=(8, 4))
        ttk.Button(assignment, text="Auswahl diesem Körper zuordnen",
                   command=self.assign).pack(fill="x")
        ttk.Button(assembly, text="Manuelle Zuordnung …",
                   command=lambda: self.toggle(assignment)).pack(fill="x", pady=(6, 0))
        self.learning_toggle = ttk.Checkbutton(assembly, text="Verständnis-Modus",
                                              variable=self.learning_mode, command=self.refresh_guide)
        self.learning_toggle.pack(anchor="w", pady=(6, 0))
        self.reset_setup_button = ttk.Button(assembly, text="Einrichtung zurücksetzen …",
                                             command=self.reset_setup)
        self.reset_setup_button.pack(fill="x", pady=(6, 0))

        self.viewer = Viewer(pane_view, self.pick, self.pick_joint, self.opengl_error,
                             on_joint_drag=self.drag_joint, on_joint_drag_end=self.kinematics.end_drag)
        view_actions = ttk.Frame(pane_view)
        view_actions.pack(side="bottom", fill="x", pady=(5, 0))
        ttk.Button(view_actions, text="Zur CAD-Nullstellung", command=self.reset_preview).pack(side="left")
        ttk.Button(view_actions, text="Ansicht einpassen (F)", command=self.viewer.fit).pack(
            side="left", padx=5)
        self.viewer.pack(fill="both", expand=True)

        self.joint_window = tk.Toplevel(root)
        self.joint_window.withdraw()
        self.joint_window.title("Gelenk bearbeiten")
        self.joint_window.transient(root)
        self.joint_window.protocol("WM_DELETE_WINDOW", self.close_joint_editor)
        self.joint_window.bind("<Escape>", lambda _event: self.close_joint_editor())
        controls = ttk.Frame(self.joint_window, padding=12)
        controls.pack(fill="both", expand=True)
        self.joint_title = tk.StringVar(value="Kein Gelenk ausgewählt")
        ttk.Label(controls, textvariable=self.joint_title, font=("Segoe UI", 13, "bold")).pack(anchor="w")
        self.joint_entries = {}
        self.parent = self.combo(controls, "Verbindet sich mit")
        self.child = self.combo(controls, "Bewegter Körper")
        self.child.bind("<<ComboboxSelected>>", self.load_joint)
        self.virtual_body = tk.BooleanVar(value=False)
        self.virtual_body_checkbox = ttk.Checkbutton(
            controls, text="Körper virtualisieren", variable=self.virtual_body, state="disabled")
        self.virtual_body_checkbox.pack(anchor="w", pady=(5, 0))
        self.kind = self.combo(controls, "Verbindung")
        for combo in (self.parent, self.child, self.kind):
            combo.configure(style="Joint.TCombobox")
        self.kind["values"] = list(KINDS)
        self.kind.current(0)
        self.kind.bind("<<ComboboxSelected>>", self.update_units)
        self.axis_details = ttk.Labelframe(controls, text="Achsdaten", padding=5)
        self.pivot = self.fields(self.axis_details, "Punkt auf der Achse · X / Y / Z (mm)", ("", "", ""))
        self.direction_picker = ttk.Combobox(self.axis_details, state="readonly", style="Joint.TCombobox",
                                             values=(*DIRECTIONS, "Eigene Richtung …"))
        self.direction_picker.bind("<<ComboboxSelected>>", self.select_direction)
        self.direction_fields = ttk.Frame(self.axis_details)
        self.direction_fields.pack(fill="x")
        self.axis = self.fields(self.direction_fields, "Richtung X / Y / Z", ("", "", ""))
        for variable in self.pivot + self.axis:
            variable.trace_add("write", self.edit_axis)
        self.options = []
        self.axis_choices = ttk.Frame(controls)
        self.axis_choice = self.combo(self.axis_choices, "Gemeinsame Zylinderachsen")
        self.axis_choice.bind("<<ComboboxSelected>>", self.choose_axis_option)
        self.flip_button = ttk.Button(controls, text="Richtung umkehren", command=self.flip_axis)
        self.flip_button.pack(anchor="w", pady=4)
        ttk.Button(controls, text="Achsdaten bearbeiten …",
                   command=lambda: self.toggle(self.axis_details)).pack(anchor="w")
        self.units = tk.StringVar()
        self.limits = self.fields(controls, self.units, ("", "", ""))
        self.update_units()
        self.learning_check = ttk.Button(controls, text="Eingaben prüfen", command=self.check_learning)
        self.preview_title = ttk.Label(controls, text="Gelenkvorschau")
        self.preview_title.pack(anchor="w", pady=(11, 0))
        self.position_info = tk.StringVar(value="CAD-Nullstellung")
        ttk.Label(controls, textvariable=self.position_info).pack(anchor="w")
        self.preview = ttk.Scale(controls, from_=0, to=1, command=self.preview_joint)
        self.preview.pack(fill="x")
        self.preview.state(["disabled"])
        ttk.Button(controls, text="Zur CAD-Nullstellung", command=self.reset_preview).pack(fill="x")
        self.joint_feedback = ttk.Label(controls, foreground="#9d2715", wraplength=310)
        joint_actions = ttk.Frame(controls)
        joint_actions.pack(fill="x", pady=(12, 0))
        self.joint_close_button = ttk.Button(joint_actions, command=self.close_joint_editor)
        self.joint_close_button.pack(side="left")
        self.save_joint_button = ttk.Button(joint_actions, text="Gelenk übernehmen", command=self.save_joint)
        self.save_joint_button.pack(side="right", padx=(8, 0))
        self.status = tk.StringVar(value="STEP-Datei öffnen. Bewegte Teile gruppieren und eine Zylinderfläche anklicken.")
        ttk.Label(root, textvariable=self.status, padding=(12, 10), wraplength=900).pack(anchor="w")
        root.protocol("WM_DELETE_WINDOW", self.close)
        self.update_bodies()
        self.refresh_guide()

    @staticmethod
    def toggle(panel):
        if panel.winfo_manager():
            panel.pack_forget()
        else:
            panel.pack(fill="x", pady=5)

    @staticmethod
    def combo(parent, label):
        ttk.Label(parent, text=label).pack(anchor="w", pady=(8, 2))
        combo = ttk.Combobox(parent, state="readonly", width=25)
        combo.pack(fill="x")
        return combo

    def fields(self, parent, label, initial):
        kwargs = {"textvariable": label} if isinstance(label, tk.StringVar) else {"text": label}
        ttk.Label(parent, **kwargs).pack(anchor="w", pady=(7, 2))
        line = ttk.Frame(parent)
        line.pack(fill="x")
        variables = [tk.StringVar(value=value) for value in initial]
        for variable in variables:
            entry = ttk.Entry(line, textvariable=variable, width=8, style="Joint.TEntry")
            entry.pack(side="left", fill="x", expand=True)
            self.joint_entries[str(variable)] = entry
            variable.trace_add("write", lambda *_args, widget=entry: widget.state(["!invalid"]))
        return variables

    def update_units(self, _event=None):
        unit = "mm" if self.kind.get() == "Schubgelenk" else "°"
        self.units.set(f"Minimum / Maximum / Tempo ({unit}, {unit}/s)")
        if _event is not None:
            self.clear_joint_feedback()
        if _event is not None and self.guide_phase == "axis":
            self.learning_checked = False
            self.configure_draft_preview()
        self.update_geometry_views()

    def choose(self, combo):
        index = combo.current()
        values = list(self.bodies)
        if index < 0:
            raise ValueError("Bitte zuerst einen Körper auswählen.")
        return values[index]

    def update_bodies(self):
        for combo in (self.parent, self.child, self.assign_body):
            previous = combo.current()
            combo["values"] = list(self.bodies.values())
            combo.current(max(0, min(previous, len(self.bodies) - 1)))
        owners = self.draft_owners if self.draft_owners is not None else self.owners
        for key, body in owners.items():
            text = self.bodies[body]
            if body == "base" and key not in self.base_parts:
                text = "Umgebung"
            self.tree.set(key, "owner", text)
        self.viewer.owners = self.geometry_owners(owners)
        self.viewer.request_draw()
        self.update_geometry_views()

    def close(self):
        if self.job is not None:
            self.status.set("Der laufende Datei-Vorgang wird beendet. Das Fenster schließt danach.")
            self.root.after(150, self.close)
            return
        if self.poll_id is not None:
            self.root.after_cancel(self.poll_id)
        if self.annotation_job is not None:
            self.root.after_cancel(self.annotation_job)
        self.geometry.close()
        self.kinematics.close()
        self.viewer.stop_draw()
        self.worker.shutdown(wait=False)
        self.root.destroy()

    def start(self, fn, callback):
        if self.job is not None:
            return
        self.open_button.state(["disabled"])
        self.export_button.state(["disabled"])
        self.ros_export_button.state(["disabled"])
        self.ros_stop_button.state(["disabled"])
        self.reset_setup_button.state(["disabled"])
        self.job = self.worker.submit(fn)

        def poll():
            self.poll_id = None
            if not self.job.done():
                self.poll_id = self.root.after(60, poll)
                return
            job, self.job = self.job, None
            try:
                callback(job.result())
            except Exception as error:
                self.status.set(str(error))
                messagebox.showerror("Dateivorgang abgebrochen", str(error), parent=self.root)
            finally:
                self.open_button.state(["!disabled"])
                self.export_button.state(["!disabled"])
                self.ros_export_button.state(["!disabled"])
                if self.ros_session_id and self.ros_session and self.ros_session.poll() is None:
                    self.ros_stop_button.state(["!disabled"])
                self.reset_setup_button.state(["!disabled" if self.cad is not None else "disabled"])

        self.poll_id = self.root.after(60, poll)

    def open_step(self):
        filename = filedialog.askopenfilename(filetypes=[("STEP (*.stp, *.step)", "*.stp *.step"),
                                                        ("Alle Dateien", "*")])
        if filename:
            self.import_step(filename)

    def import_step(self, filename):
        self.status.set(f"Öffne {Path(filename).name} …")
        def load():
            cad = read_step(filename)
            return cad, prepare_view(cad)

        self.start(load, lambda model: self.show_model(model[0], Path(filename).name, model[1]))

    def show_model(self, cad, filename, prepared=None):
        self.cancel_guide()
        self.kinematics.target = None
        self.kinematics.focus_joint = None
        self.cad = cad
        self.step_filename = filename
        self.bodies = {"base": "Sockel"}
        self.owners = dict.fromkeys(sorted(leaves(cad)), "base")
        self.joints = {}
        self.virtual_bodies.clear()
        self.base_parts = set()
        self.last_body = "base"
        self.saved_warning = ""
        try:
            chain = load_chain(self.chain_directory, cad)
        except (OSError, ValueError, TypeError, KeyError, AttributeError) as error:
            chain = None
            self.saved_warning = f" Gespeicherte Kette konnte nicht geladen werden: {error}"
        if chain is not None:
            (self.bodies, self.owners, self.joints, self.base_parts, self.last_body,
             self.virtual_bodies) = chain
        self.next_body = 1
        while f"body_{self.next_body}" in self.bodies:
            self.next_body += 1
        self.selected_axis = None
        self.tree.delete(*self.tree.get_children())
        for key, row in cad.occurrences.items():
            self.tree.insert(row["parent"] or "", "end", iid=key, text=row["name"],
                             open=row["parent"] is None)
        self.viewer.joints = self.joints
        self.update_bodies()
        self.reset_preview()
        self.preview.state(["disabled"])
        self.clear_fields()
        self.viewer.load(cad, prepared)
        self.toggle_opengl()
        self.viewer.active = set(self.base_parts)
        self.set_combo(self.child, self.last_body)
        self.load_joint()
        warning = f" {sum(map(len, cad.unmeshed.values()))} Flächen ohne Netz." if cad.unmeshed else ""
        saved = f" {len(self.joints)} gespeicherte Verbindungen geladen." if chain else ""
        self.status.set(f"{filename} · {len(self.owners)} Bauteilvorkommen."
                        f"{saved}{warning}{self.saved_warning}")
        self.refresh_guide()

    def selected_leaves(self):
        if self.cad is None:
            return set()
        return self.leaves_under(self.tree.selection())

    def leaves_under(self, nodes):
        return {key for key in self.owners if any(key == node or key.startswith(node + ".")
                                                  for node in nodes)}

    def toggle_opengl(self):
        self.viewer.set_opengl(self.opengl.get())

    def opengl_error(self, error):
        self.opengl.set(False)
        self.status.set(f"OpenGL nicht verfügbar. Kompatible Darstellung aktiv. {error}")

    def reset_setup(self):
        if self.cad is None or self.job is not None:
            return
        if not messagebox.askyesno(
                "Einrichtung zurücksetzen",
                "Sockel, Gelenke, Achsen und alle Bauteilzuordnungen für diese STEP-Datei "
                "werden auch aus der gespeicherten Einrichtung gelöscht. "
                "Das CAD-Modell bleibt geöffnet.",
                icon="warning", default="no", parent=self.root):
            return
        try:
            clear_chain(self.chain_directory, self.cad)
        except OSError as error:
            messagebox.showerror("Zurücksetzen fehlgeschlagen", str(error), parent=self.root)
            return

        self.cancel_guide()
        self.tree.selection_remove(*self.tree.selection())
        self.bodies = {"base": "Sockel"}
        self.owners = dict.fromkeys(self.owners, "base")
        self.joints = {}
        self.virtual_bodies.clear()
        self.base_parts.clear()
        self.last_body = "base"
        self.next_body = 1
        self.saved_warning = ""
        self.kinematics.target = None
        self.kinematics.focus_joint = None
        self.viewer.joints = self.joints
        self.group_pick.set(False)
        self.body_name.delete(0, "end")
        self.axis_choice.configure(values=())
        self.axis_choice.set("")
        self.kind.current(0)
        self.update_bodies()
        self.load_joint()
        self.status.set("Einrichtung zurückgesetzt. Mit „Sockel festlegen“ neu beginnen.")
        self.refresh_guide()

    def select_tree(self, _event=None):
        if self.guide_phase in SELECTION_PHASES:
            self.guide_parts = self.selected_leaves()
            self.refresh_guide()
            return
        self.viewer.active = (self.moving_parts(self.guide_child) if self.guide_phase == "axis"
                              else self.selected_leaves())
        self.viewer.request_draw()

    def set_combo(self, combo, body):
        combo.current(list(self.bodies).index(body))

    def geometry_owners(self, owners):
        if not self.virtual_bodies:
            return owners
        followers = {}
        for joint in self.joints.values():
            followers.setdefault(joint.parent, []).append(joint.child)
        targets = {}
        for body in self.virtual_bodies:
            target = body
            while target in self.virtual_bodies and len(followers.get(target, ())) == 1:
                target, = followers[target]
            targets[body] = body if target in self.virtual_bodies else target
        return {key: targets.get(body, body) for key, body in owners.items()}

    def moving_parts(self, body):
        if body is None or body == "base":
            return set(self.base_parts)
        moved = {body}
        for _ in self.joints:
            moved.update(key for key, joint in self.joints.items() if joint.parent in moved)
        owners = self.draft_owners if self.draft_owners is not None else self.owners
        return {key for key, owner in self.geometry_owners(owners).items() if owner in moved}

    def persist(self):
        try:
            save_chain(self.chain_directory, self.cad, self.bodies, self.owners,
                       self.joints, self.base_parts, self.last_body, virtual_bodies=self.virtual_bodies)
        except (OSError, ValueError) as error:
            self.status.set(f"Die Änderung ist aktiv. Speichern fehlgeschlagen: {error}")

    def refresh_guide(self):
        self.reset_setup_button.state(["!disabled" if self.cad is not None and self.job is None
                                       else "disabled"])
        phase = self.guide_phase
        self.learning_toggle.state(["disabled" if phase else "!disabled"])
        if phase == "axis" and self.learning_mode.get():
            self.axis_details.pack(fill="x", pady=5, before=self.flip_button)
            position = {"before": self.direction_fields} if self.direction_fields.winfo_manager() else {}
            self.direction_picker.pack(fill="x", pady=(6, 0), **position)
            if self.direction_picker.get() != "Eigene Richtung …":
                self.direction_fields.pack_forget()
            self.learning_check.pack(fill="x", before=self.preview_title)
        else:
            self.learning_check.pack_forget()
            self.direction_picker.pack_forget()
            self.direction_fields.pack(fill="x")
        for combo in (self.parent, self.child):
            combo.state(["disabled" if phase else "!disabled"])
        self.guide_button.state(["!disabled" if self.guide_parts and phase in SELECTION_PHASES
                                 else "disabled"])
        self.joint_close_button.configure(text="Abbrechen" if phase == "axis" else "Schließen")
        if phase in SELECTION_PHASES:
            self.guide_hint.pack_forget()
            self.selection_notice.pack(fill="x")
            if phase == "child":
                self.guide_reparent.pack(side="left", padx=(5, 0))
            else:
                self.guide_reparent.pack_forget()
            labels = {
                "base": ("Sockel festlegen", "Bitte wähle die festen Bauteile"),
                "parent": ("Ausgangspunkt wählen", "Bitte wähle den Sockel oder einen verbundenen Körper"),
                "child": (f"Gelenk ab {self.bodies.get(self.guide_parent, 'Sockel')} hinzufügen",
                          "Bitte wähle die Bauteile des bewegten Körpers"),
            }
            title, instruction = labels[phase]
            self.selection_title.set(title)
            self.guide_text.set(f"{instruction} in der Grafik oder links im Baugruppenbaum. "
                                "Bestätige mit „Fertig“.\n"
                                f"Ausgewählt: {len(self.guide_parts)} · Klick in der Grafik wählt an oder ab.")
            self.viewer.active = self.guide_parts
        else:
            self.selection_notice.pack_forget()
            self.guide_hint.pack(anchor="w")
        if phase == "axis":
            if self.learning_mode.get():
                self.guide_text.set("Lagerstelle ansehen, X/Y/Z ablesen und die Richtung wählen. "
                                    "Dreht oder schiebt sich das Teil? Danach Eingaben prüfen.")
            else:
                self.guide_text.set("Achspfeil prüfen oder passende Zylinderfläche anklicken. "
                                    "Grenzen eingeben und Gelenk übernehmen.")
            self.viewer.active = self.moving_parts(self.guide_child)
        elif phase is None and self.base_parts:
            self.guide_text.set(f"{len(self.joints)} Verbindungen bestätigt. "
                                "Weitere Gelenke über „Gelenk hinzufügen“.")
        elif phase is None:
            self.guide_text.set("STEP öffnen, dann den Sockel wählen." if self.cad is None
                                else "Mit „Sockel festlegen“ beginnen.")
        self.viewer.request_draw()
        self.update_geometry_views()

    def current_axis(self):
        axis = None
        if self.guide_phase == "axis":
            if self.learning_mode.get() and not self.learning_checked:
                return None
            values = self.viewer.axis_overlay
            if values is not None and KINDS[self.kind.get()] != "fixed":
                key = None
                if self.selected_axis is not None and same_axis(values, self.selected_axis[1]):
                    key = self.selected_axis[0]
                axis = AxisView(self.guide_parent, self.guide_child, *values, key, True)
        elif self.cad is not None and self.guide_phase is None:
            joint = self.joints.get(self.choose(self.child))
            if joint is not None and joint.kind != "fixed":
                key = source_occurrence(joint)
                axis = AxisView(joint.parent, joint.child, joint.pivot_mm, joint.axis, key, False)
        return axis

    def geometry_report(self):
        owners = self.draft_owners if self.draft_owners is not None else self.owners
        return self.geometry.report_sections(self.cad, self.base_parts, self.bodies, owners,
                                             self.joints, self.current_axis())

    def update_geometry_views(self):
        self.geometry.request()
        self.kinematics.request()
        if self.annotation_job is None:
            self.annotation_job = self.root.after_idle(self.sync_annotations)

    def kinematics_state(self):
        joints = self.viewer.joints
        draft = self.guide_child if self.guide_phase == "axis" else None
        if self.learning_mode.get() and not self.learning_checked:
            draft = None
        if draft is not None and KINDS.get(self.kind.get()) == "fixed":
            joints = joints | {draft: Joint(self.guide_parent, draft, "fixed", (0, 0, 0), (0, 0, 1))}
        return joints, self.viewer.values, draft

    def sync_annotations(self):
        self.annotation_job = None
        axis = self.current_axis()
        marked = self.cad is not None and self.guide_phase is None
        owners = self.viewer.owners
        mark_key = (id(self.cad), tuple(self.joints.items()), tuple(owners.items())) if marked else None
        if mark_key != self.mark_key:
            self.viewer.marks = joint_marks(self.cad, self.joints, owners) if marked else ()
            self.mark_key = mark_key
        self.viewer.selected_joint = axis.child if axis else None
        diameter = None
        self.viewer.reference_overlay = None
        self.viewer.complete_dimensions = self.all_measurements.get()
        if self.cad is not None:
            if self.cad_reference and self.guide_phase == "axis":
                key, (point, direction), radius = self.cad_reference
                axis = AxisView(self.guide_parent, self.guide_child, point, direction, key, True)
                if not self.learning_checked:
                    self.viewer.reference_overlay = point, direction
                diameter = 2*radius
            floor = self.geometry.floor_for(self.cad, self.base_parts) if axis else None
            message = cad_measurements(axis, floor, self.joints, self.viewer.size_mm,
                                       diameter, self.all_measurements.get())
            self.measure_frame.configure(text="Maße der eingetragenen Achse"
                                         if axis and axis.source_key is None else "Maße aus der STEP-Datei")
            self.measure_label.configure(text=message)
            if not self.measure_frame.winfo_manager():
                self.measure_frame.pack(fill="x", pady=(0, 5), before=self.viewer)
            self.viewer.dimensions = dimensions(axis, floor, self.joints, self.all_measurements.get())
            if diameter is not None:
                self.viewer.dimensions += (diameter_dimension(axis, diameter),)
        else:
            self.measure_frame.pack_forget()
            self.viewer.dimensions = ()
        self.viewer.request_draw()

    def pick_joint(self, child):
        if self.job is None and self.guide_phase is None and child in self.joints:
            self.set_combo(self.child, child)
            self.load_joint()
            self.show_joint_editor()
            self.status.set(f"Gelenk {child[5:]} ausgewählt. Details unter „Geometrie & Rechnung“.")

    def drag_joint(self, child, delta, first_move):
        joint = self.joints.get(child)
        if self.job is not None or self.guide_phase is not None or joint is None or joint.kind == "fixed":
            return
        if first_move:
            self.kinematics.show_drag(child)
        value = self.viewer.values.get(child, 0) + delta
        self.viewer.values[child] = max(joint.lower, min(joint.upper, value))
        self.viewer.selected_joint = child
        self.viewer.active = self.moving_parts(child)
        self.viewer.request_interactive()
        self.kinematics.request()

    def open_joint_from_tree(self, event):
        body = self.owners.get(self.tree.identify_row(event.y))
        if self.job is None and self.guide_phase is None and body and body != "base":
            self.set_combo(self.child, body)
            self.load_joint()
            self.show_joint_editor()

    def show_joint_editor(self):
        if self.joint_window.state() == "withdrawn":
            self.root.update_idletasks()
            width = self.joint_window.winfo_reqwidth()
            right = self.root.winfo_rootx() + self.root.winfo_width()
            x = max(0, min(right + 8, self.root.winfo_screenwidth() - width - 18))
            y = max(0, min(self.panes.winfo_rooty(),
                           self.root.winfo_screenheight() - self.joint_window.winfo_reqheight() - 48))
            # Keep the model visible when the editor cannot fit beside the main window.
            self.panes.pack_configure(padx=(12, max(12, right - x + 12)))
            self.joint_window.geometry(f"+{x}+{y}")
        self.joint_window.deiconify()
        self.joint_window.lift()

    def hide_joint_editor(self):
        self.joint_window.withdraw()
        self.panes.pack_configure(padx=12)

    def close_joint_editor(self):
        if self.guide_phase == "axis":
            self.cancel_guide()
            self.status.set("Gelenkentwurf verworfen.")
        else:
            self.hide_joint_editor()

    def select_phase(self, phase):
        self.tree.selection_remove(*self.tree.selection())
        self.guide_parts = set()
        self.guide_phase = phase
        self.refresh_guide()

    def start_base(self):
        if self.cad is None or self.job is not None:
            return
        self.cancel_guide()
        self.select_phase("base")

    def start_joint(self):
        if self.cad is None or self.job is not None:
            return
        if not self.base_parts:
            self.status.set("Bitte zuerst den Sockel festlegen.")
            return
        if self.guide_phase == "axis":
            self.status.set("Das aktuelle Gelenk zuerst übernehmen oder abbrechen.")
            return
        self.cancel_guide()
        self.guide_parent = self.last_body
        self.select_phase("child")

    def pick_parent(self):
        if self.guide_phase == "child":
            self.select_phase("parent")

    def cancel_guide(self):
        self.hide_joint_editor()
        self.guide_phase = None
        if self.draft_owners is not None:
            self.bodies.pop(self.guide_child, None)
            self.draft_owners = None
            self.update_bodies()
            self.load_joint()
        self.clear_study_reference()
        self.guide_parts = set()
        self.guide_parent = self.guide_child = None
        self.viewer.active = set()
        self.viewer.joints = self.joints
        self.reset_preview()
        self.refresh_guide()

    def confirm_guide(self):
        selected = self.guide_parts
        if not selected or self.job is not None:
            return
        if self.guide_phase == "base":
            if any(self.owners[key] != "base" for key in selected):
                self.status.set("Der Sockel darf keine bereits bewegten Bauteile enthalten.")
                return
            self.base_parts = set(selected)
            self.guide_phase = None
            self.update_bodies()
            self.viewer.active = self.base_parts
            self.status.set("Sockel festgelegt. Jetzt das erste Gelenk hinzufügen.")
            self.persist()
            self.refresh_guide()
            return
        if self.guide_phase == "parent":
            owners = {self.owners[key] for key in selected}
            if len(owners) != 1 or not owners <= {"base", *self.joints} or (
                    owners == {"base"} and not selected <= self.base_parts):
                self.status.set("Bitte einen einzelnen, bereits verbundenen Körper auswählen.")
                return
            self.guide_parent = owners.pop()
            self.select_phase("child")
            return
        if self.guide_phase != "child":
            return
        if selected & self.base_parts or any(self.owners[key] != "base" for key in selected):
            self.status.set("Nur noch nicht zugeordnete Teile wählen. Sockel und vorhandene Gelenke bleiben bestehen.")
            return
        child = f"body_{self.next_body}"
        self.guide_child = child
        self.bodies[child] = f"Körper {self.next_body}"
        self.draft_owners = self.owners | dict.fromkeys(selected, child)
        self.update_bodies()
        self.set_combo(self.child, child)
        self.load_joint()
        self.set_combo(self.parent, self.guide_parent)
        if self.learning_mode.get():
            self.kind.set("")
        else:
            self.kind.current(0)
        self.update_units()
        self.guide_phase = "axis"
        self.configure_draft_preview()
        parent_parts = (self.base_parts if self.guide_parent == "base" else
                        {key for key, owner in self.owners.items() if owner == self.guide_parent})
        if self.learning_mode.get():
            self.study_candidates = axis_options(self.cad, sorted(parent_parts), sorted(selected))
            if self.study_candidates:
                self.measure_choice.configure(values=[
                    f"Lagerstelle {i} · X {readable_mm(point[0])}"
                    for i, (_, (point, _), _) in enumerate(self.study_candidates, 1)])
                self.measure_choice.pack(side="right", padx=(5, 0))
                if len(self.study_candidates) == 1:
                    self.measure_choice.current(0)
                    self.select_study_candidate()
                    self.status.set("Türkis markiert die Lagerstelle. Maße ablesen und selbst eintragen.")
                else:
                    self.status.set("Wähle über dem Modell eine Lagerstelle, um ihre Maße anzuzeigen.")
            else:
                self.status.set("Klicke zum Abmessen auf eine sichtbare Zylinderfläche.")
            self.refresh_guide()
            self.show_joint_editor()
            return
        suggestion = suggest_axis(self.cad, sorted(parent_parts), sorted(selected))
        if suggestion is not None:
            self.apply_axis(*suggestion)
            self.status.set("Koaxiales Zylinderpaar erkannt. Achsvorschlag und Drehsinn prüfen.")
        else:
            self.options = axis_options(self.cad, sorted(parent_parts), sorted(selected))
            if self.options:
                self.axis_choice["values"] = [
                    f"X {pivot[0]:.1f} · Y {pivot[1]:.1f} · Z {pivot[2]:.1f} mm"
                    for _, (pivot, _), _ in self.options]
                self.axis_choice.set("")
                self.axis_choices.pack(fill="x", before=self.flip_button)
                self.status.set("Gemeinsame Zylinderachsen gefunden. Einen Kandidaten auswählen "
                                "und den Pfeil prüfen oder eine Fläche anklicken.")
            else:
                self.status.set("Keine eindeutige Achse. Auf eine Zylinderfläche der Verbindung klicken.")
        self.refresh_guide()
        self.show_joint_editor()

    def update_assignment(self, selected, target):
        if target != "base" and selected & self.base_parts:
            raise ValueError("Die als Sockel markierten Bauteile bleiben fest.")
        updated = self.owners | dict.fromkeys(selected, target)
        empty = set(self.bodies) - set(updated.values())
        if "base" in empty:
            raise ValueError("Mindestens ein Bauteil muss in der Basis bleiben.")
        if empty:
            self.joints = {key: joint for key, joint in self.joints.items()
                           if key not in empty and joint.parent not in empty}
            self.virtual_bodies.intersection_update(self.joints)
            for key in empty:
                del self.bodies[key]
        self.owners = updated
        self.viewer.joints = self.joints
        self.reset_preview()
        self.update_bodies()
        self.load_joint()
        self.status.set(f"{len(selected)} Vorkommen zugeordnet. Gelenke nach Umbauten erneut prüfen.")
        if self.last_body not in self.joints:
            self.last_body = "base"
        self.persist()
        self.refresh_guide()

    def add_body(self):
        selected = self.selected_leaves()
        label = self.body_name.get().strip()
        if self.job is not None or self.guide_phase is not None:
            return
        if not selected or not label or label in self.bodies.values():
            self.status.set("Bauteile in der Baugruppe auswählen und einen eindeutigen Körpernamen eingeben.")
            return
        identifier = f"body_{self.next_body}"
        self.bodies[identifier] = label
        try:
            self.update_assignment(selected, identifier)
        except ValueError as error:
            del self.bodies[identifier]
            self.status.set(str(error))
            return
        while f"body_{self.next_body}" in self.bodies:
            self.next_body += 1
        self.child.current(list(self.bodies).index(identifier))
        self.load_joint()
        self.show_joint_editor()
        self.body_name.delete(0, "end")

    def assign(self):
        if self.job is not None or self.guide_phase is not None:
            return
        selected = self.selected_leaves()
        if not selected:
            self.status.set("Zuerst Bauteile in der Baugruppe auswählen.")
            return
        try:
            self.update_assignment(selected, self.choose(self.assign_body))
        except ValueError as error:
            self.status.set(str(error))

    @staticmethod
    def put(fields, values):
        for field, value in zip(fields, values):
            field.set(f"{value:.9g}" if isinstance(value, (float, int)) else value)

    @staticmethod
    def numbers(fields):
        return tuple(float(field.get().replace(",", ".")) for field in fields)

    def clear_joint_feedback(self):
        for widget in (*self.joint_entries.values(), self.parent, self.child,
                       self.kind, self.direction_picker):
            widget.state(["!invalid"])
        self.joint_feedback.pack_forget()

    def show_joint_feedback(self, message, widgets=()):
        self.joint_feedback.configure(text=message)
        self.joint_feedback.pack(fill="x", pady=(8, 0), before=self.save_joint_button.master)
        for widget in widgets:
            widget.state(["invalid"])
        if widgets:
            widgets[0].focus_set()
        self.status.set(message)

    def joint_numbers(self):
        values = []
        missing = []
        for fields, label in ((self.pivot, "Achspunkt"), (self.axis, "Achsrichtung"),
                              (self.limits, "Minimum, Maximum und Tempo")):
            numbers = []
            invalid = []
            for field in fields:
                try:
                    number, = self.numbers((field,))
                except ValueError:
                    number = math.nan
                numbers.append(number)
                if not math.isfinite(number):
                    invalid.append(self.joint_entries[str(field)])
            if invalid:
                if fields is self.pivot or fields is self.axis:
                    self.axis_details.pack(fill="x", pady=5, before=self.flip_button)
                if fields is self.axis and not self.direction_fields.winfo_manager():
                    invalid = [self.direction_picker]
                missing.append((label, invalid))
            values.append(tuple(numbers))
        if missing:
            labels = " · ".join(label for label, _ in missing)
            self.show_joint_feedback(f"Bitte ergänze gültige Werte für: {labels}.",
                                     [widget for _, widgets in missing for widget in widgets])
            return None
        return values

    def clear_fields(self):
        self.clear_joint_feedback()
        self.selected_axis = None
        self.learning_checked = False
        self.options = []
        self.axis_choices.pack_forget()
        self.direction_picker.set("Achsrichtung wählen …")
        for fields in (self.axis, self.pivot, self.limits):
            self.put(fields, ("", "", ""))

    def edit_axis(self, *_args):
        self.learning_checked = False
        try:
            pivot = self.numbers(self.pivot)
            direction = normalize(self.numbers(self.axis))
            self.viewer.axis_overlay = (pivot, direction) if all(map(math.isfinite, pivot)) else None
        except ValueError:
            self.viewer.axis_overlay = None
        if self.guide_phase == "axis":
            self.configure_draft_preview()
        self.viewer.request_draw()
        self.update_geometry_views()

    def configure_draft_preview(self):
        self.reset_preview()
        self.viewer.joints = self.joints
        kind = KINDS.get(self.kind.get())
        if (self.viewer.axis_overlay is None or kind in {None, "fixed"}
                or (self.learning_mode.get() and not self.learning_checked)):
            self.preview.state(["disabled"])
            return
        pivot, axis = self.viewer.axis_overlay
        draft = Joint(self.guide_parent, self.guide_child, kind, pivot, axis)
        self.viewer.joints = self.joints | {self.guide_child: draft}
        range_limit = 5 if kind == "revolute" else 2
        self.preview.configure(from_=-range_limit, to=range_limit)
        self.preview.set(0)
        self.preview.state(["!disabled"])
        self.position_info.set("Kurze Vorschau in der STEP-Stellung")

    def pick(self, key, face, additive=False):
        if self.job is not None:
            return
        if key is None:
            self.status.set("Für die Flächenauswahl zuerst zur CAD-Nullstellung zurückkehren.")
            return
        if self.guide_phase in SELECTION_PHASES:
            selected = self.cad.occurrences[key]["parent"] if self.group_pick.get() else key
            parts = self.leaves_under((selected or key,))
            current = self.selected_leaves()
            updated = current - parts if parts <= current else current | parts
            self.tree.selection_set(*sorted(updated))
            self.tree.see(key)
            self.select_tree()
            return
        if self.guide_phase == "axis":
            owner = self.draft_owners[key]
            if (owner not in {self.guide_parent, self.guide_child}
                    or (owner == "base" and key not in self.base_parts)):
                self.status.set("Eine Zylinderfläche an einem der beiden beteiligten Körper wählen.")
                return
        else:
            self.tree.selection_set(key)
            self.tree.see(key)
        if face.axis is None:
            self.status.set("Diese Fläche ist kein analytischer Zylinder. Zylinderfläche anklicken oder Werte eingeben.")
            return
        if self.learning_mode.get():
            if self.guide_phase == "axis":
                self.measure_choice.set("")
                self.set_study_reference((key, axis_values(self.cad.occurrences[key], face), face.axis[2]))
                self.status.set("Die Maße der gewählten Zylinderfläche stehen über dem Modell.")
            return
        self.apply_axis(key, axis_values(self.cad.occurrences[key], face))
        radius = face.axis[2]
        self.status.set(f"Zylinder erkannt · Radius {radius:.3f} mm. Drehsinn und Grenzen prüfen.")

    def apply_axis(self, key, values):
        self.put(self.pivot, values[0])
        self.put(self.axis, values[1])
        self.selected_axis = (key, values)
        self.update_geometry_views()

    def choose_axis_option(self, _event=None):
        index = self.axis_choice.current()
        if not self.learning_mode.get() and self.guide_phase == "axis" and 0 <= index < len(self.options):
            key, values, _ = self.options[index]
            self.apply_axis(key, values)
            self.status.set("Achskandidat ausgewählt. Pfeil und Drehsinn in der Vorschau prüfen.")

    def clear_study_reference(self):
        self.cad_reference = None
        self.study_candidates = []
        self.measure_choice.set("")
        self.measure_choice.pack_forget()

    def select_study_candidate(self, _event=None):
        index = self.measure_choice.current()
        if self.guide_phase == "axis" and 0 <= index < len(self.study_candidates):
            self.set_study_reference(self.study_candidates[index])
            self.status.set("Maße der gewählten Lagerstelle ablesen und Eingaben prüfen.")

    def set_study_reference(self, reference):
        if reference != self.cad_reference:
            self.cad_reference = reference
            self.learning_checked = False
            self.configure_draft_preview()
            self.update_geometry_views()

    def select_direction(self, _event=None):
        self.direction_picker.state(["!invalid"])
        direction = DIRECTIONS.get(self.direction_picker.get())
        self.put(self.axis, direction or ("", "", ""))
        if direction is None:
            self.direction_fields.pack(fill="x")
        else:
            self.direction_fields.pack_forget()

    def flip_axis(self):
        try:
            direction = tuple(-x for x in self.numbers(self.axis))
            self.put(self.axis, direction)
            if self.direction_picker.get() in DIRECTIONS:
                self.direction_picker.set(next(label for label, values in DIRECTIONS.items()
                                               if direction == values))
        except ValueError:
            self.status.set("Zuerst eine Achse auswählen oder eingeben.")

    def check_learning(self):
        if self.guide_phase != "axis" or not self.learning_mode.get() or self.job is not None:
            return
        kind = KINDS.get(self.kind.get())
        if kind is None:
            self.status.set("Wähle zuerst Drehgelenk, Schubgelenk oder Starr.")
            return
        if kind == "fixed":
            feedback = "Starre Verbindung. Begründe im Arbeitsblatt, warum sie keine Achse benötigt."
        else:
            if self.viewer.axis_overlay is None:
                self.status.set("Trage einen endlichen Achspunkt und eine Richtung in X, Y, Z ein.")
                return
            point, direction = self.viewer.axis_overlay
            if not math.isclose(math.hypot(*self.numbers(self.axis)), 1, abs_tol=.01):
                self.status.set("Normiere deinen Richtungsvektor auf Länge 1.")
                return
            parent_parts = (self.base_parts if self.guide_parent == "base" else
                            {key for key, owner in self.owners.items() if owner == self.guide_parent})
            result = check_study_axis(self.cad, parent_parts, self.moving_parts(self.guide_child),
                                      point, direction)
            if result is False:
                self.status.set("Die Linie passt nicht. Prüfe Bezugssystem, Achspunkt und Richtung.")
                return
            feedback = ("Achslinie passt zur CAD-Referenz. Prüfe Gelenkart und Drehsinn in der Vorschau."
                        if result else "Kein CAD-Referenzpaar. Begründe die Achse im Arbeitsblatt "
                        "und prüfe die Bewegung mit der Vorschau.")
        self.learning_checked = True
        self.clear_joint_feedback()
        self.configure_draft_preview()
        self.update_geometry_views()
        self.status.set(feedback)

    def load_joint(self, _event=None):
        self.reset_preview()
        try:
            child = self.choose(self.child)
        except ValueError:
            return
        joint = self.joints.get(child)
        self.virtual_body.set(child in self.virtual_bodies)
        self.virtual_body_checkbox.state(["disabled" if child == "base" else "!disabled"])
        self.joint_title.set("Kein Gelenk ausgewählt" if child == "base" else f"Gelenk {child[5:]}")
        self.clear_fields()
        self.preview.state(["disabled"])
        if joint:
            self.parent.current(list(self.bodies).index(joint.parent))
            self.kind.set(next(label for label, kind in KINDS.items() if kind == joint.kind))
            factor = 180/math.pi if joint.kind == "revolute" else 1
            self.put(self.pivot, joint.pivot_mm)
            self.put(self.axis, joint.axis)
            self.put(self.limits, tuple(v*factor for v in (joint.lower, joint.upper, joint.speed)))
            if joint.kind != "fixed":
                self.preview.configure(from_=joint.lower*factor, to=joint.upper*factor)
                self.preview.state(["!disabled"])
                self.preview.set(0)
            self.viewer.active = self.moving_parts(child)
        self.update_units()

    def save_joint(self):
        if self.job is not None or self.guide_phase not in {None, "axis"}:
            return
        self.clear_joint_feedback()
        kind = KINDS.get(self.kind.get())
        if kind is None:
            self.show_joint_feedback("Bitte wähle eine Gelenkart.", [self.kind])
            return
        try:
            parent, child = self.choose(self.parent), self.choose(self.child)
            if self.guide_phase == "axis":
                parent, child = self.guide_parent, self.guide_child
            if not self.cad or parent == child or child == "base":
                self.show_joint_feedback("Bitte wähle zwei verschiedene Körper. Die Basis bleibt fest.",
                                         [self.parent, self.child])
                return
            if kind != "fixed":
                values = self.joint_numbers()
                if values is None:
                    return
                pivot, direction, (lower, upper, speed) = values
                try:
                    axis = normalize(direction)
                except ValueError as error:
                    self.axis_details.pack(fill="x", pady=5, before=self.flip_button)
                    self.show_joint_feedback(str(error), [self.joint_entries[str(v)] for v in self.axis])
                    return
                invalid = []
                if lower > 0 or lower >= upper:
                    invalid.append(self.joint_entries[str(self.limits[0])])
                if upper < 0 or lower >= upper:
                    invalid.append(self.joint_entries[str(self.limits[1])])
                if speed <= 0:
                    invalid.append(self.joint_entries[str(self.limits[2])])
                if invalid:
                    self.show_joint_feedback(
                        "Minimum und Maximum müssen die CAD-Nullstellung einschließen. "
                        "Das Minimum muss kleiner als das Maximum sein, das Tempo positiv.", invalid)
                    return
            virtual_only = (self.guide_phase is None and child in self.joints
                            and self.virtual_body.get() != (child in self.virtual_bodies)
                            and not self.joint_has_unsaved_changes(include_virtual=False))
            if (self.learning_mode.get() and not virtual_only
                    and (self.guide_phase != "axis" or not self.learning_checked)):
                self.show_joint_feedback("Bitte klicke zuerst auf „Eingaben prüfen“."
                                         if self.guide_phase == "axis" else
                                         "Bitte lege das Gelenk im Verständnis-Modus geführt an.")
                return
            if virtual_only:
                joint = self.joints[child]
            elif kind == "fixed":
                joint = Joint(parent, child, kind, (0, 0, 0), (0, 0, 1))
            else:
                factor = math.pi/180 if kind == "revolute" else 1
                limits = tuple(n*factor for n in (lower, upper, speed))
                source = "Benutzereingabe"
                old = self.joints.get(child)
                if old and old.parent == parent and math.dist(pivot, old.pivot_mm) < 1e-4:
                    if math.dist(axis, old.axis) < 1e-6:
                        source = old.source
                if self.selected_axis is not None:
                    key, (candidate, direction) = self.selected_axis
                    owners = self.draft_owners if self.draft_owners is not None else self.owners
                    if (owners.get(key) in {parent, child}
                            and math.dist(pivot, candidate) < 1e-4
                            and min(math.dist(axis, direction),
                                    math.dist(axis, tuple(-x for x in direction))) < 1e-6):
                        source = f"Zylinderfläche von Vorkommen {key}, bestätigt"
                joint = Joint(parent, child, kind, pivot, axis, *limits, source=source)
            trial = self.joints | {child: joint}
            owners = self.draft_owners if self.draft_owners is not None else self.owners
            validate_chain(self.cad, self.bodies, owners, trial, self.base_parts)
            if self.draft_owners is not None:
                self.owners = self.draft_owners
                self.draft_owners = None
                self.guide_phase = None
                self.clear_study_reference()
                self.guide_child = self.guide_parent = None
                self.guide_parts = set()
                while f"body_{self.next_body}" in self.bodies:
                    self.next_body += 1
            self.joints[child] = joint
            if self.virtual_body.get():
                self.virtual_bodies.add(child)
            else:
                self.virtual_bodies.discard(child)
            self.viewer.joints = self.joints
            self.last_body = child
            self.update_bodies()
            self.set_combo(self.child, child)
            self.load_joint()
            if child in self.virtual_bodies:
                self.status.set(f"{self.bodies[child]} ist virtuell. Seine Geometrie folgt "
                                "dem nächsten Körper mit CAD-Geometrie in der Gelenkkette.")
            else:
                self.status.set(f"Gelenk {child[5:]} übernommen. Gelbe Teile bewegen sich mit.")
            self.persist()
            self.refresh_guide()
            self.hide_joint_editor()
        except (ValueError, KeyError) as error:
            self.show_joint_feedback(f"Gelenk prüfen: {error}")

    def preview_joint(self, value):
        if self.guide_phase == "axis":
            child = self.guide_child
            joint = self.viewer.joints.get(child)
        elif self.joints:
            child = self.choose(self.child)
            joint = self.joints.get(child)
        else:
            return
        if joint is None or joint.kind == "fixed":
            return
        degrees = joint.kind == "revolute"
        number = float(value)
        self.viewer.values = {child: math.radians(number) if degrees else number}
        self.position_info.set(f"{number:.2f} {'°' if degrees else 'mm'} relativ zur STEP-Stellung")
        self.viewer.active = self.moving_parts(child)
        self.viewer.request_interactive()
        self.kinematics.request()

    def reset_preview(self):
        self.preview.set(0)
        self.viewer.values = {}
        self.position_info.set("CAD-Nullstellung")
        self.viewer.request_draw()
        self.kinematics.request()

    def joint_has_unsaved_changes(self, *, include_virtual=True):
        try:
            current = self.joints.get(self.choose(self.child))
            if current is None:
                return False
            if include_virtual and self.virtual_body.get() != (current.child in self.virtual_bodies):
                return True
            if (self.choose(self.parent) != current.parent or KINDS[self.kind.get()] != current.kind):
                return True
            if current.kind == "fixed":
                return False
            factor = 180 / math.pi if current.kind == "revolute" else 1
            groups = ((self.pivot, current.pivot_mm), (self.axis, current.axis),
                      (self.limits, tuple(value * factor for value in
                                          (current.lower, current.upper, current.speed))))
            return any(not math.isclose(value, expected, rel_tol=1e-8, abs_tol=1e-9)
                       for fields, stored in groups
                       for value, expected in zip(self.numbers(fields), stored))
        except (ValueError, KeyError):
            return True

    def select_collision_exceptions(self, saved):
        candidates = bearing_pairs(self.joints, self.virtual_bodies)
        if not candidates:
            return ()
        dialog = tk.Toplevel(self.root)
        dialog.title("Lagerkontakte in MoveIt")
        dialog.transient(self.root)
        body = ttk.Frame(dialog, padding=16)
        body.pack(fill="both", expand=True)
        ttk.Label(body, wraplength=420, justify="left", text=(
            "Wähle nur Lagerpaare aus, deren Kontakt konstruktiv beabsichtigt ist. "
            "MoveIt überspringt für jedes gewählte Paar die gegenseitige Kollisionsprüfung "
            "auch während der Bewegung. Ohne Auswahl prüft MoveIt alle Paare."
        )).pack(anchor="w", pady=(0, 10))
        choices = []
        for parent, child in candidates:
            flag = tk.BooleanVar(master=dialog, value=(parent, child) in saved)
            ttk.Checkbutton(body, text=f"{self.bodies[parent]} ↔ {self.bodies[child]}",
                            variable=flag).pack(anchor="w")
            choices.append(((parent, child), flag))
        result = None

        def confirm():
            nonlocal result
            result = tuple(pair for pair, flag in choices if flag.get())
            dialog.destroy()

        buttons = ttk.Frame(body)
        buttons.pack(fill="x", pady=(12, 0))
        ttk.Button(buttons, text="Weiter", command=confirm).pack(side="right")
        ttk.Button(buttons, text="Abbrechen", command=dialog.destroy).pack(side="right", padx=8)
        dialog.grab_set()
        dialog.wait_window()
        return result

    def stop_ros(self):
        identifier = self.ros_session_id
        if not identifier:
            return

        def stopped(_):
            self.ros_session_id = None
            self.status.set("ROS-2-Sitzung wird beendet.")

        self.start(lambda: stop_ros_export(identifier), stopped)

    def export_owners(self):
        owners = self.geometry_owners(self.owners)
        unresolved = self.virtual_bodies.intersection(owners.values())
        if unresolved:
            names = ", ".join(self.bodies[body] for body in sorted(unresolved))
            raise ValueError(f"{names}: Jeder virtuelle Körper braucht für seine CAD-Teile "
                             "genau einen nachfolgenden Körper pro Gelenkschritt.")
        validate(self.bodies, owners, leaves(self.cad), self.joints, self.virtual_bodies)
        return owners

    def export_ros(self):
        if self.job is not None:
            return
        if self.cad is None:
            self.status.set("Bitte zuerst eine STEP-Datei öffnen.")
            return
        if self.guide_phase is not None:
            self.status.set("Die aktuelle Auswahl zuerst übernehmen oder abbrechen.")
            return
        if self.joint_has_unsaved_changes():
            discard = messagebox.askyesno(
                "Gelenk bearbeiten", "Ungespeicherte Eingaben für dieses Gelenk verwerfen? "
                "Mit Nein kehrst du zurück und kannst das Gelenk übernehmen.", parent=self.root)
            if not discard:
                self.status.set("Gelenk übernehmen und den Export erneut starten.")
                return
            self.load_joint()
        try:
            owners = self.export_owners()
        except ValueError as error:
            self.status.set(str(error))
            return
        cad = self.cad
        previous = self.ros_export_names.get(cad.sha256)
        moving = sum(joint.kind != "fixed" for joint in self.joints.values())
        summary = (f"{len(self.owners)} Bauteilvorkommen, {moving} bewegliche und "
                   f"{len(self.joints)-moving} feste Gelenke. "
                   f"{sum(owner == 'base' and part not in self.base_parts for part, owner in self.owners.items())} "
                   "Umgebungsteile bleiben an der Basis sichtbar.")
        label = RosStartDialog(self.root, summary, previous or suggested_name(self.step_filename)).result
        if label is None:
            return
        exceptions = self.select_collision_exceptions(self.ros_collision_exceptions.get((cad.sha256, label), ()))
        if exceptions is None:
            return
        # The ZIP also serves as a transferable fallback when ROS is unavailable.
        filename = filedialog.asksaveasfilename(defaultextension=".zip",
                                               initialfile=f"{Path(self.step_filename).stem}.zip",
                                               filetypes=[("Robotermodell", "*.zip")], parent=self.root)
        if not filename:
            return
        bodies, joints = dict(self.bodies), dict(self.joints)
        owners, virtual_bodies = dict(owners), set(self.virtual_bodies)
        self.status.set("Exportiere Modell und starte ROS 2 …")

        def export_and_start():
            export_bundle(filename, cad, bodies, owners, joints, exceptions, virtual_bodies=virtual_bodies)
            return start_ros_export(Path(filename).resolve(), label, previous == label)

        def ready(result):
            self.ros_session, info = result
            command = info["command"]
            self.ros_session_id = info["session_id"]
            self.ros_export_names[cad.sha256] = command.removeprefix("ros2 ").removesuffix(".step")
            self.ros_collision_exceptions[cad.sha256, label] = exceptions
            contacts = info.get("collisions_at_zero") or []
            note = " · CAD-Nullstellung kollidiert: " + ", ".join(
                " ↔ ".join(pair) for pair in contacts) if contacts else ""
            self.status.set(f"RViz bereit · Wieder starten mit {command}{note}")
            self.root.clipboard_clear()
            self.root.clipboard_append(command)

        self.start(export_and_start, ready)

    def export(self):
        if self.cad is None:
            self.status.set("Bitte zuerst eine STEP-Datei öffnen.")
            return
        if self.guide_phase is not None:
            self.status.set("Die aktuelle Auswahl zuerst übernehmen oder abbrechen.")
            return
        try:
            owners = self.export_owners()
        except ValueError as error:
            self.status.set(str(error))
            return
        filename = filedialog.asksaveasfilename(defaultextension=".zip", initialfile="robotermodell.zip",
                                               filetypes=[("Robotermodell", "*.zip")])
        if filename:
            cad, bodies, joints = self.cad, dict(self.bodies), dict(self.joints)
            owners, virtual_bodies = dict(owners), set(self.virtual_bodies)
            self.status.set("Exportiere Modellpaket …")
            self.start(lambda: export_bundle(filename, cad, bodies, owners, joints,
                                             virtual_bodies=virtual_bodies),
                       lambda _: self.status.set(f"Modellpaket gespeichert: {filename}"))


def main():
    root = tk.Tk()
    app = Assistant(root, use_opengl=True)
    if len(sys.argv) > 1:
        app.import_step(sys.argv[1])
    root.mainloop()


if __name__ == "__main__":
    main()

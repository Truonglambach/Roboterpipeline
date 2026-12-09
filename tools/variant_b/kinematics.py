"""Live transforms in the exported link frames and geometric Jacobian in the base frame."""
from dataclasses import replace
import math
import tkinter as tk
from tkinter import font, ttk

from model import motion


def transforms_and_jacobian(joints, values, target):
    import numpy as np

    local = {}
    for child, joint in joints.items():
        parent = joints.get(joint.parent)
        parent_pivot = parent.pivot_mm if parent else (0, 0, 0)
        transform = np.eye(4)
        transform[:3, 3] = np.subtract(joint.pivot_mm, parent_pivot)
        q = values.get(child, 0)
        if joint.kind == "revolute" and q:
            centered = replace(joint, pivot_mm=(0, 0, 0))
            transform[:3, :3] = np.array([motion(centered, q, basis) for basis in np.eye(3)]).T
        if joint.kind == "prismatic":
            transform[:3, 3] += np.multiply(q, joint.axis)
        local[child] = transform

    chain = []
    while target != "base":
        if target not in joints:
            return local, None
        chain.append(joints[target])
        target = joints[target].parent

    world = np.eye(4)
    axes = []
    for joint in reversed(chain):
        axis = world[:3, :3] @ joint.axis
        world = world @ local[joint.child]
        if joint.kind != "fixed":
            axes.append((joint, axis, world[:3, 3]))
    point = world[:3, 3]
    columns = {}
    for joint, axis, pivot in axes:
        if joint.kind == "revolute":
            column = (*np.cross(axis, point - pivot), *axis)
        else:
            column = (*axis, 0, 0, 0)
        columns[joint.child] = column
    return local, columns


BACKGROUND = "#0c1117"
TEXT = "#e3edf5"
MUTED = "#a7bbc9"
ACCENT = "#72d8c8"
HIGHLIGHT = "#ffbf77"
CELL = 10
CARD = CELL * 4 + 4


def number(value):
    if abs(value) < .0005:
        value = 0.0
    text = f"{value:.3f}"
    if len(text) >= CELL:
        text = f"{value:.3g}"
    return text.rjust(CELL)


def joint_name(key):
    return "Gelenk " + key.removeprefix("body_")


class KinematicsWindow:
    def __init__(self, root, state):
        self.root = root
        self.state = state
        self.window = self.pending = None
        self.target = None
        self.choices = ()

    def show(self):
        if self.window is not None:
            self.window.lift()
            return
        self.target = None
        self.choices = ()
        self.window = tk.Toplevel(self.root, background=BACKGROUND)
        self.window.title("Kinematik live")
        self.window.protocol("WM_DELETE_WINDOW", self.close)
        width = min(920, max(435, self.root.winfo_width() - 345))
        height = min(680, self.root.winfo_screenheight() - 105)
        self.window.geometry(f"{width}x{height}+{max(0, self.root.winfo_x()+12)}+75")
        self.window.minsize(435, 330)
        header = tk.Frame(self.window, background=BACKGROUND, padx=14, pady=12)
        header.pack(fill="x")
        tk.Label(header, text="Kinematik live", background=BACKGROUND, foreground=ACCENT,
                 font=("Segoe UI", 16, "bold")).pack(anchor="w")
        target_row = tk.Frame(header, background=BACKGROUND, pady=6)
        target_row.pack(fill="x")
        tk.Label(target_row, text="Endkörper für Jacobi-Matrix", background=BACKGROUND,
                 foreground=TEXT).pack(side="left")
        self.endpoint = ttk.Combobox(target_row, state="disabled", width=25)
        self.endpoint.pack(side="left", padx=(10, 0))
        self.endpoint.bind("<<ComboboxSelected>>", self.select_target)

        frame = tk.Frame(self.window, bg=BACKGROUND)
        frame.pack(fill="both", expand=True)
        scroll = ttk.Scrollbar(frame)
        self.fixed_font = font.nametofont("TkFixedFont").copy()
        self.fixed_font.configure(size=11)
        self.display = tk.Text(frame, wrap="none", background=BACKGROUND, foreground=TEXT,
                               font=self.fixed_font, state="disabled", padx=14, pady=8,
                               highlightthickness=0, borderwidth=0, yscrollcommand=scroll.set,
                               selectbackground="#234251")
        scroll.config(command=self.display.yview)
        scroll.pack(side="right", fill="y")
        self.display.pack(side="left", fill="both", expand=True)
        for tag, color in (("section", ACCENT), ("muted", MUTED), ("active", HIGHLIGHT)):
            self.display.tag_configure(tag, foreground=color)
        self.display.bind("<Configure>", lambda _event: self.request())
        self.request()

    def select_target(self, _event):
        self.target = self.choices[self.endpoint.current()]
        self.request()

    def request(self):
        if self.window is not None and self.pending is None:
            self.pending = self.root.after(24, self.refresh)

    def refresh(self):
        self.pending = None
        joints, values, draft = self.state()
        choices = tuple(joints)
        if choices != self.choices:
            self.choices = choices
            self.endpoint.config(values=[joint_name(key) for key in choices],
                                 state="readonly" if choices else "disabled")
        selected = self.target if self.target in joints else next(reversed(joints), None)
        if selected is None:
            self.endpoint.set("")
        else:
            self.endpoint.current(choices.index(selected))

        position = self.display.yview()[0]
        self.display.config(state="normal")
        self.display.delete("1.0", "end")
        if selected is None:
            self.write("STEP öffnen, Sockel wählen und eine Gelenkachse festlegen.", "muted")
        else:
            transforms, jacobian = transforms_and_jacobian(joints, values, selected)
            chars = (self.display.winfo_width() - 28) // max(1, self.fixed_font.measure("0"))
            self.draw_transforms(joints, values, draft, transforms, max(1, chars // (CARD + 2)))
            self.draw_jacobian(jacobian, selected, max(1, (chars - 10) // CELL))
        self.display.config(state="disabled")
        self.display.yview_moveto(position)

    def write(self, text="", tag=""):
        self.display.insert("end", text + "\n", tag)

    def draw_transforms(self, joints, values, draft, transforms, per_row):
        self.write("TRANSFORMATIONEN  ·  Elternkörper → Kindkörper", "section")
        self.write("4 × 4   Drehung links, Position rechts in mm", "muted")
        for start in range(0, len(self.choices), per_row):
            keys = self.choices[start:start+per_row]
            self.write()
            for key in keys:
                title = joint_name(key) + ("  [Vorschau]" if key == draft else "")
                self.display.insert("end", title.ljust(CARD+2), "active" if values.get(key) else "section")
            self.write()
            labels = ["Sockel" if joints[key].parent == "base" else joint_name(joints[key].parent)
                      for key in keys]
            self.write("  ".join(f"{label} → {joint_name(key)}".ljust(CARD)
                                 for key, label in zip(keys, labels)), "muted")
            self.write("  ".join(joint_value(joints[key], values.get(key, 0)).ljust(CARD)
                                 for key in keys), "muted")
            for row in range(4):
                brackets = ("┌", "┐") if row == 0 else ("└", "┘") if row == 3 else ("│", "│")
                self.write("  ".join(brackets[0] + "".join(map(number, transforms[key][row]))
                                     + " " + brackets[1] for key in keys))

    def draw_jacobian(self, jacobian, end, chunk):
        self.write()
        self.write(f"JACOBI-MATRIX  ·  Sockel → {joint_name(end)}", "section")
        if jacobian is None:
            self.write("Der Endkörper ist noch nicht durchgehend mit dem Sockel verbunden.", "muted")
            return
        self.write(f"6 × {len(jacobian)}   Geschwindigkeit am Ursprung des Endkörpers", "muted")
        if not jacobian:
            self.write("Die gewählte Verbindungskette enthält keine beweglichen Gelenke.", "muted")
            return
        self.write("J · dq/dt ergibt v in mm/s und ω in rad/s.", "muted")
        self.write("Spalten beziehen sich auf rad (Drehung) bzw. mm (Schub).", "muted")
        keys = tuple(jacobian)
        for start in range(0, len(keys), chunk):
            cols = keys[start:start+chunk]
            self.write()
            self.write(" " * 8 + "".join(("G" + key.removeprefix("body_")).rjust(CELL) for key in cols),
                       "section")
            for row, label in enumerate(("v_x", "v_y", "v_z", "ω_x", "ω_y", "ω_z")):
                self.write(f"{label:>5}  │" + "".join(number(jacobian[key][row]) for key in cols) + " │")

    def close(self):
        if self.pending is not None:
            self.root.after_cancel(self.pending)
            self.pending = None
        if self.window is not None:
            self.window.destroy()
            self.window = None


def joint_value(joint, q):
    if joint.kind == "fixed":
        return "Starr"
    if joint.kind == "revolute":
        return f"Drehung   q = {math.degrees(q):+.2f}°"
    return f"Schub     q = {q:+.2f} mm"

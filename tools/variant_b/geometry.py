"""Read-only CAD measurements and the geometry inspector window."""
from dataclasses import dataclass
from functools import lru_cache
from io import BytesIO
import math
import tkinter as tk
from tkinter import ttk
from typing import NamedTuple

from cad import transform
from guide import CylinderMatch, axis_values, explain_axis, same_axis


def n(value, digits=3):
    if abs(value) < .5 * 10**-digits:
        value = 0
    return f"{value:.{digits}f}"


class Formula(NamedTuple):
    tex: str


def number(value, digits=3):
    return n(value, digits).replace(".", "{,}")


def vector(values):
    return r"\left(" + r";\,".join(map(number, values)) + r"\right)^{\mathsf{T}}"


MM = r"\,\mathrm{mm}"


@lru_cache(maxsize=256)
def render_formula(tex, dpi, max_width):
    from matplotlib.font_manager import FontProperties
    from matplotlib.mathtext import math_to_image
    from PIL import Image

    with BytesIO() as buffer:
        math_to_image(f"${tex}$", buffer, FontProperties(size=12, math_fontfamily="stix"),
                      dpi=2*dpi, format="png", color="#173852")
        buffer.seek(0)
        with Image.open(buffer) as image:
            width = min(round(image.width/2), max_width)
            height = max(1, round(image.height*width/image.width))
            return image.resize((width, height), Image.Resampling.LANCZOS)


def base_floor(cad, keys):
    return min(sum(row[i] * point[i] for i in range(3)) + row[3]
               for key in keys
               for occurrence in (cad.occurrences[key],)
               for row in (occurrence["placement_mm"][2],)
               for face in cad.definitions[occurrence["definition"]]
               for point in face.vertices)


def subtract(a, b):
    return tuple(x-y for x, y in zip(a, b))


def reference_point(parent_key, joints, floor):
    parent = joints.get(parent_key)
    if parent is not None and parent.kind != "fixed":
        return parent.pivot_mm, "zum Achspunkt des vorherigen Körpers"
    if parent_key == "base" and floor is not None:
        return (0, 0, floor), "zum Sockelbezug"
    return None, ""


@dataclass(frozen=True)
class AxisView:
    parent: str
    child: str
    point: tuple
    direction: tuple
    source_key: str | None
    draft: bool


@dataclass(frozen=True)
class Dimension:
    name: str
    start: tuple
    end: tuple
    value: float


@dataclass(frozen=True)
class JointMark:
    child: str
    point: tuple
    frame: str
    occurrence: str | None
    faces: tuple


def source_occurrence(joint):
    prefix = "Zylinderfläche von Vorkommen "
    return joint.source[len(prefix):].split(",", 1)[0] if joint.source.startswith(prefix) else None


def dimensions(axis, floor, joints, complete=False):
    if axis is None:
        return ()
    point = axis.point
    result = []
    if floor is not None:
        foot = (*point[:2], floor)
        result.append(Dimension("H", foot, point, point[2] - floor))
    reference, _ = reference_point(axis.parent, joints, floor)
    if reference is not None:
        start = reference
        for index, label in enumerate(("ΔX", "ΔY", "ΔZ")):
            end = (*point[:index+1], *reference[index+1:])
            if result and start == result[0].start and end == result[0].end:
                break
            result.append(Dimension(label, start, end, end[index] - start[index]))
            start = end
    if complete:
        start = (0, 0, 0)
        for i, labels in enumerate((("ΔX",), ("ΔY",), ("H", "ΔZ"))):
            end = (*point[:i+1], *(0,) * (2-i))
            if not any(d.name in labels and math.isclose(d.value, point[i], abs_tol=.0005)
                       for d in result):
                result.append(Dimension(f"Punkt {'XYZ'[i]}", start, end, point[i]))
            start = end
    return tuple(result)


def overall_dimensions(center, size):
    lo, hi = (tuple(c + sign*s/2 for c, s in zip(center, size)) for sign in (-1, 1))
    return (
        Dimension("Gesamt X", (lo[0], hi[1], lo[2]), (hi[0], hi[1], lo[2]), size[0]),
        Dimension("Gesamt Y", (lo[0], lo[1], lo[2]), (lo[0], hi[1], lo[2]), size[1]),
        Dimension("Gesamt Z", (hi[0], hi[1], lo[2]), (hi[0], hi[1], hi[2]), size[2]),
    )


def diameter_dimension(axis, diameter):
    u = axis.direction
    cross = (u[2], 0, -u[0]) if abs(u[1]) < .9 else (0, u[2], -u[1])
    radius = diameter / (2 * math.hypot(*cross))
    start, end = (tuple(p + sign*radius*v for p, v in zip(axis.point, cross))
                  for sign in (-1, 1))
    return Dimension("Ø", start, end, diameter)


def readable_mm(value, digits=3):
    return n(value, digits).rstrip("0").rstrip(".").replace(".", ",") + " mm"


def cad_measurements(axis, floor, joints, size, diameter, complete):
    lines = []
    if axis is not None:
        x, y, z = axis.point
        lines.append(f"Punkt auf der Achse   X {readable_mm(x)}  ·  Y {readable_mm(y)}  ·  Z {readable_mm(z)}")
        major = max(range(3), key=lambda i: abs(axis.direction[i]))
        alignment = ("Senkrecht (Z)" if major == 2 else f"Waagerecht ({'XYZ'[major]})")
        if abs(axis.direction[major]) < .9999:
            alignment = "Schräg"
        detail = []
        if floor is not None:
            detail.append(f"Höhe über Sockel {readable_mm(z-floor)}")
        detail.append(f"Achslage {alignment}")
        if diameter is not None:
            detail.append(f"Ø {readable_mm(diameter)}")
        lines.append("  ·  ".join(detail))
        if complete:
            reference, _ = reference_point(axis.parent, joints, floor)
            if reference is not None:
                dx, dy, dz = subtract(axis.point, reference)
                lines.append(f"Versatz zum Bezugspunkt   X {readable_mm(dx)}  ·  "
                             f"Y {readable_mm(dy)}  ·  Z {readable_mm(dz)}")
            components = " / ".join(n(v, 6).rstrip("0").rstrip(".").replace(".", ",")
                                    for v in axis.direction)
            lines.append(f"Richtung (X / Y / Z)   {components} · Vorzeichen frei wählbar")
    if size is not None and (complete or axis is None):
        sizes = "  ·  ".join(f"{letter} {readable_mm(span, 1)}" for letter, span in zip("XYZ", size))
        lines.append("Gesamtmaße (ca.)   " + sizes)
    return "\n".join(lines)


def joint_marks(cad, joints, owners):
    marks = []
    for child, joint in joints.items():
        if joint.kind == "fixed":
            continue
        key = source_occurrence(joint)
        frame = owners.get(key)
        faces = []
        point = joint.pivot_mm
        if key in cad.occurrences and frame in {child, joint.parent}:
            row = cad.occurrences[key]
            for face in cad.definitions[row["definition"]]:
                if face.axis is None or not face.triangles:
                    continue
                values = axis_values(row, face)
                if math.dist(values[0], point) < 1e-3 and same_axis(values, (point, joint.axis)):
                    faces.append(face)
            if faces:
                largest = max(faces, key=lambda face: len(face.triangles))
                triangle = largest.triangles[len(largest.triangles)//2]
                center = tuple(sum(axis)/3 for axis in zip(*(largest.vertices[i] for i in triangle)))
                point = transform(row["placement_mm"], center)
        marks.append(JointMark(child, point, frame if faces else joint.parent,
                               key if faces else None, tuple(map(id, faces))))
    return tuple(marks)


def sections(cad, floor, bodies, joints, axis, comparison: CylinderMatch | None):
    """Return prose and typeset formula lines in the STEP zero pose."""
    if cad is None:
        return [("Geometrie und Rechnung", ("Öffne eine STEP-Datei und lege den Sockel fest.",))]
    output = [("Sockelbezug und Gelenkkette",
               ("Alle Maße gelten in der CAD-Nullstellung. X und Y beziehen sich auf den STEP-Ursprung.",))]

    if floor is None:
        output.append(("Sockelhöhe", ("Noch kein Sockel markiert.",)))
    else:
        output.append(("Sockelhöhe", (Formula(rf"Z_{{\mathrm{{Sockel}}}}={number(floor)}{MM}"),
                                      "Tiefster Netzpunkt der gewählten Sockelteile.")))
    for key, joint in joints.items():
        labels = f"{bodies[joint.parent]} → {bodies[key]}"
        if joint.kind == "fixed":
            lines = ("Starre Verbindung ohne Gelenkachse.",)
        else:
            values = [rf"\mathbf{{P}}={vector(joint.pivot_mm)}{MM}"]
            if floor is not None:
                values.append(rf"h={number(joint.pivot_mm[2]-floor)}{MM}")
            reference, _ = reference_point(joint.parent, joints, floor)
            if reference is not None:
                values.append(rf"\mathbf{{\Delta}}={vector(subtract(joint.pivot_mm, reference))}{MM}")
            lines = tuple(map(Formula, values))
        output.append((f"Gelenk {key.removeprefix('body_')} · {labels}", lines))

    if axis is None:
        return [("Rechnung", ("Wähle einen Achskandidaten oder ein bestätigtes Gelenk.",)), *output]
    heading = f"Rechnung · Gelenk {axis.child.removeprefix('body_')}"
    if axis.draft:
        heading += " (Vorschau)"
    point_z = axis.point[2]
    calculation = [(heading, (
        "Die Zylinderachse ist eine Gerade durch den Achspunkt mit der Richtung des Einheitsvektors.",
        Formula(r"\mathbf{g}(t)=\mathbf{P}+t\mathbf{u}"),
        Formula(rf"\mathbf{{P}}={vector(axis.point)}{MM}"),
        Formula(rf"\mathbf{{u}}={vector(axis.direction)}"),
    ))]
    if floor is not None:
        calculation.append(("Höhe über der Sockelunterkante", (
            Formula(r"h=P_z-Z_{\mathrm{Sockel}}"),
            Formula(rf"h\approx ({number(point_z)}-({number(floor)})){MM}={number(point_z-floor)}{MM}"),
            "Die Höhe gehört zum gewählten Punkt P auf der Achse. "
            "Ein anderer Punkt auf einer vertikalen Achse kann eine andere Höhe haben.",
        )))
    reference, label = reference_point(axis.parent, joints, floor)
    if reference is not None:
        delta = subtract(axis.point, reference)
        calculation.append((f"Versatz {label}", (
            Formula(r"\mathbf{\Delta}=\mathbf{P}-\mathbf{P}_{\mathrm{Bezug}}"),
            Formula(rf"\mathbf{{P}}_{{\mathrm{{Bezug}}}}={vector(reference)}{MM}"),
            Formula(rf"(\Delta x,\,\Delta y,\,\Delta z)^{{\mathsf{{T}}}}\approx {vector(delta)}{MM}"),
            Formula(r"d_{xy}=\sqrt{(\Delta x)^2+(\Delta y)^2}"),
            Formula(rf"d_{{xy}}\approx\sqrt{{({number(delta[0])})^2+({number(delta[1])})^2}}"
                    rf"{MM}\approx {number(math.hypot(*delta[:2]))}{MM}"),
        )))

    if comparison is None:
        message = ("Für diese Achse liegt kein gemeinsames Zylinderpaar vor. "
                   "Ein Klick kann auch die Mittellinie einer einzelnen Fläche übernehmen.")
        if axis.source_key is None:
            message = "Die Achskoordinaten wurden manuell eingetragen. Es liegen keine zwei Vergleichsflächen vor."
        return [*calculation, ("Gemeinsame Zylinderachsen", (message,)), *output]

    a, u_a = comparison.parent_axis
    b, u_b = comparison.child_axis
    name_a = cad.occurrences[comparison.parent_key]["name"]
    name_b = cad.occurrences[comparison.child_key]["name"]
    diff = subtract(a, b)
    alpha = sum(x*y for x, y in zip(diff, u_b))
    calculation.extend([
        ("Gemeinsame Zylinderachsen", (
            f"A · {name_a}",
            Formula(rf"\mathbf{{P}}_A={vector(a)}{MM}"),
            Formula(rf"\mathbf{{u}}_A={vector(u_a)}"),
            f"B · {name_b}",
            Formula(rf"\mathbf{{P}}_B={vector(b)}{MM}"),
            Formula(rf"\mathbf{{u}}_B={vector(u_b)}"),
        )),
        ("Parallelität und seitlicher Abstand", (
            Formula(rf"\left|\mathbf{{u}}_A\cdot\mathbf{{u}}_B\right|\approx {number(comparison.alignment, 6)}"),
            Formula(r"\left|\mathbf{u}_A\cdot\mathbf{u}_B\right|\geq 0{,}9999"),
            "Der Betrag berücksichtigt auch entgegengesetzte Richtungen.",
            Formula(rf"\mathbf{{v}}=\mathbf{{P}}_A-\mathbf{{P}}_B\approx {vector(diff)}{MM}"),
            Formula(rf"\mathbf{{v}}\cdot\mathbf{{u}}_B\approx {number(alpha)}{MM}"),
            Formula(r"d=\left\Vert\mathbf{v}-(\mathbf{v}\cdot\mathbf{u}_B)\mathbf{u}_B\right\Vert"),
            Formula(rf"d\approx {number(comparison.offset, 6)}{MM}"),
            Formula(rf"d\leq {number(comparison.tolerance)}{MM}\quad\mathrm{{(Toleranz)}}"),
        )),
    ])
    a0, a1 = comparison.parent_interval
    b0, b1 = comparison.child_interval
    rule = (("Radien dürfen hier verschieden sein.", Formula(rf"L>-0{{,}}750{MM}"))
            if comparison.relaxed else
            (Formula(rf"|r_A-r_B|\leq {number(comparison.tolerance)}{MM}"), Formula(r"L>0")))
    calculation.append(("Radien und axiale Bereiche", (
        Formula(rf"r_A={number(comparison.parent_radius)}{MM}\quad r_B={number(comparison.child_radius)}{MM}"),
        "Die axialen Intervalle entstehen durch Projektion auf die Achse B ab ihrem Achspunkt.",
        Formula(r"s(\mathbf{Q})=(\mathbf{Q}-\mathbf{P}_B)\cdot\mathbf{u}_B"),
        Formula(rf"[a_0;\,a_1]=[{number(a0)};\,{number(a1)}]{MM}"),
        Formula(rf"[b_0;\,b_1]=[{number(b0)};\,{number(b1)}]{MM}"),
        Formula(r"L=\min(a_1,b_1)-\max(a_0,b_0)"),
        Formula(rf"L\approx ({number(min(a1, b1))}-({number(max(a0, b0))})){MM}"),
        Formula(rf"L\approx {number(comparison.overlap)}{MM}"),
        "Eine negative Überdeckung entspricht einer axialen Lücke.",
        *rule,
    )))
    calculation.append(("Bedeutung", ("Die Geometrie liefert einen Achskandidaten. Gelenkart, "
                                      "Bewegungsrichtung und Grenzen werden im Assistenten bestätigt.",)))
    return [*calculation, *output]


class GeometryInspector:
    def __init__(self, root, report):
        self.root = root
        self.report = report
        self.window = None
        self.pending = None
        self.floor_key = None
        self.floor = None
        self.compare_key = None
        self.comparison = None

    def floor_for(self, cad, base_parts):
        floor_key = (id(cad), frozenset(base_parts))
        if floor_key != self.floor_key:
            self.floor = base_floor(cad, base_parts) if cad is not None and base_parts else None
            self.floor_key = floor_key
        return self.floor

    def report_sections(self, cad, base_parts, bodies, owners, joints, axis):
        floor = self.floor_for(cad, base_parts)
        compare_key = None
        if cad is not None and axis is not None and axis.source_key:
            parents = (tuple(sorted(base_parts)) if axis.parent == "base" and base_parts else
                       tuple(sorted(key for key, owner in owners.items() if owner == axis.parent)))
            children = tuple(sorted(key for key, owner in owners.items() if owner == axis.child))
            compare_key = (id(cad), parents, children, axis.source_key, axis.point, axis.direction)
        if compare_key != self.compare_key:
            self.comparison = (explain_axis(cad, parents, children, axis.source_key,
                                            (axis.point, axis.direction)) if compare_key else None)
            self.compare_key = compare_key
        return sections(cad, floor, bodies, joints, axis, self.comparison)

    def show(self):
        if self.window is not None:
            self.window.lift()
            return
        self.window = tk.Toplevel(self.root)
        self.window.title("Geometrie & Rechnung")
        self.window.protocol("WM_DELETE_WINDOW", self.close)
        self.root.update_idletasks()
        w = min(500, max(360, self.root.winfo_screenwidth() - self.root.minsize()[0] - 30))
        h = min(730, self.root.winfo_screenheight() - 100)
        x = self.root.winfo_x() + self.root.winfo_width() + 12
        if x + w > self.root.winfo_screenwidth():
            x = self.root.winfo_screenwidth() - w - 10
            available = x - 16
            if available >= self.root.minsize()[0]:
                self.root.geometry(f"{min(self.root.winfo_width(), available)}x"
                                   f"{self.root.winfo_height()}+0+{max(25, self.root.winfo_y())}")
        y = max(35, min(55, self.root.winfo_y()))
        self.window.geometry(f"{w}x{h}+{max(0, x)}+{y}")
        self.window.minsize(330, 300)
        frame = ttk.Frame(self.window, padding=10)
        frame.pack(fill="both", expand=True)
        ttk.Label(frame, text="Geometrie & Rechnung",
                  font=("Segoe UI", 14, "bold")).pack(anchor="w", pady=(0, 8))
        scroll = ttk.Scrollbar(frame)
        self.text = tk.Text(frame, wrap="word", font=("Segoe UI", 10),
                            yscrollcommand=scroll.set, padx=8, pady=6)
        scroll.config(command=self.text.yview)
        scroll.pack(side="right", fill="y")
        self.text.pack(side="left", fill="both", expand=True)
        self.text.tag_configure("heading", font=("Segoe UI", 10, "bold"), foreground="#173852",
                                spacing3=3)
        self.text.tag_configure("section", font=("Segoe UI", 12, "bold"), foreground="#173852")
        self.text.tag_configure("formula", lmargin1=8, spacing1=2, spacing3=2)
        self.window.update_idletasks()
        self.text.bind("<Configure>", lambda _event: self.request())
        self.shown = None
        self.refresh()

    def request(self):
        if self.window is not None and self.pending is None:
            self.pending = self.root.after_idle(self.refresh)

    def refresh(self):
        from PIL import ImageTk

        self.pending = None
        content = tuple(self.report())
        width = max(50, self.text.winfo_width() - 32)
        dpi = round(self.text.winfo_fpixels("1i"))
        if self.shown == (content, width, dpi):
            return
        position = self.text.yview()[0]
        images = {line.tex: ImageTk.PhotoImage(render_formula(line.tex, dpi, width), master=self.text)
                  for line in {line for _, lines in content for line in lines
                               if isinstance(line, Formula)}}
        self.text.config(state="normal")
        self.text.delete("1.0", "end")
        for title, lines in content:
            tag = "section" if title.startswith(("Rechnung", "Gemeinsame Zylinderachsen", "Sockelbezug")) else "heading"
            self.text.insert("end", title + "\n", tag)
            for line in lines:
                if isinstance(line, Formula):
                    start = self.text.index("end-1c")
                    self.text.image_create("end", image=images[line.tex], align="center")
                    self.text.insert("end", "\n")
                    self.text.tag_add("formula", start, "end-1c")
                else:
                    self.text.insert("end", line + "\n")
            self.text.insert("end", "\n")
        self.images = images
        self.shown = (content, width, dpi)
        self.text.config(state="disabled")
        self.text.yview_moveto(position)

    def close(self):
        if self.pending is not None:
            self.root.after_cancel(self.pending)
            self.pending = None
        if self.window is not None:
            self.window.destroy()
            self.window = None
            self.images = {}

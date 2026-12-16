"""Orthographic CAD viewer with pointer navigation and analytic face selection."""
from functools import lru_cache
import math
import tkinter as tk

from cad import transform
from geometry import overall_dimensions, readable_mm
from model import pose_point


PALETTE = ("#5496b2", "#cc865a", "#72a588", "#978cbe", "#c9aa61", "#6689ce")
DEFAULT_ANGLE = (-0.65, -0.50)
DETAIL_TRIANGLES = 18000
FULL_DETAIL_LIMIT = 200_000
MOTION_TRIANGLES = 2600
DRAG_THRESHOLD = 5
IDLE_DETAIL_MS = 260
JOINT_COLOR = "#69e4f1"
SELECTED_JOINT_COLOR = "#ffb45d"
DIMENSION_COLOR = "#a8ecff"
DIMENSION_FOCUS = "#ffdf63"
DIMENSION_SHADOW = "#07111a"
DRAW_MESH = """
    set ids {}
    foreach {tint x1 y1 x2 y2 x3 y3} $triangles {
        lappend ids [$canvas create polygon $x1 $y1 $x2 $y2 $x3 $y3 -fill $tint -outline $tint -tags mesh]
    }
    return $ids
"""

RETINT_MESH = """
    foreach {tint items} $changes {
        foreach item $items {
            $canvas itemconfigure $item -fill $tint -outline $tint
        }
    }
"""


@lru_cache(maxsize=32)
def shades(color):
    rgb = tuple(int(color[i:i+2], 16) for i in (1, 3, 5))
    return tuple("#%02x%02x%02x" % tuple(int(channel*(.58 + .42 * level/63))
                                        for channel in rgb) for level in range(64))


def clustered_part(faces, placement, spacing):
    """Collapse nearby vertices across face boundaries, keeping each triangle's face."""
    cells, results, seen = {}, [], set()
    for face in faces:
        keys = []
        for point in face.vertices:
            x, y, z = point
            key = round(x/spacing), round(y/spacing), round(z/spacing)
            if key not in cells:
                cells[key] = transform(placement, tuple(v*spacing for v in key))
            keys.append(key)
        for i, j, k in face.triangles:
            a, b, c = keys[i], keys[j], keys[k]
            if a == b or b == c or a == c:
                continue
            identity = tuple(sorted((a, b, c)))
            if identity not in seen:
                seen.add(identity)
                results.append((face, cells[a], cells[b], cells[c]))
    return results


def prepare_view(model):
    import numpy as np

    low, high = [math.inf]*3, [-math.inf]*3
    detail, occurrences = [], []
    for key, row in model.occurrences.items():
        if row["definition"] is not None:
            occurrences.append((key, row, model.definitions[row["definition"]]))
    triangles_total = sum(len(face.triangles) for _, _, faces in occurrences for face in faces)
    stride = 1 if triangles_total <= FULL_DETAIL_LIMIT else math.ceil(triangles_total / DETAIL_TRIANGLES)

    for identifier, row, faces in occurrences:
        points = np.asarray([point for face in faces for point in face.vertices])
        placement = np.asarray(row["placement_mm"])
        world = points @ placement[:, :3].T + placement[:, 3]
        low = np.minimum(low, world.min(axis=0))
        high = np.maximum(high, world.max(axis=0))
        part = []
        offset = 0
        for face in faces:
            indices = face.triangles[(-offset) % stride::stride]
            offset += len(face.triangles)
            if not indices and face.axis is not None:
                indices = face.triangles[:1]
            if not indices:
                continue
            vertices = {i: transform(row["placement_mm"], face.vertices[i])
                        for i in {i for triangle in indices for i in triangle}}
            part.extend((face, vertices[a], vertices[b], vertices[c]) for a, b, c in indices)
        detail.append((identifier, part))

    center = tuple((a+b)/2 for a, b in zip(low, high))
    span = max(1, *(b-a for a, b in zip(low, high)))
    if DETAIL_TRIANGLES < triangles_total <= 800_000 and len(occurrences) <= 80:
        # Compact assemblies can retain a connected surface instead of sparse
        # individual facets. Clamp the cell size for small fixtures and screws.
        motion = []
        for i, (key, row, faces) in enumerate(occurrences):
            sampled = detail[i][1]
            points = [point for _, *triangle in sampled for point in triangle]
            extent = max(max(axis)-min(axis) for axis in zip(*points))
            placement = row["placement_mm"]
            full = (clustered_part(faces, placement, min(span/72, max(.05, extent/13)))
                    if stride > 1 else sampled)
            fast = clustered_part(faces, placement, min(span/25, max(.05, extent/9)))
            detail[i] = key, full or sampled
            motion.append((key, fast or full or sampled))
        return detail, motion, center, span, stride > 1, tuple(high-low)

    step = max(1, math.ceil(sum(len(part) for _, part in detail) / MOTION_TRIANGLES))
    motion = detail if step == 1 else [(key, part[::step]) for key, part in detail]
    return detail, motion, center, span, stride > 1, tuple(high-low)


class Viewer(tk.Canvas):
    def __init__(self, parent, on_pick, on_joint_pick=None, on_gl_error=None,
                 on_joint_drag=None, on_joint_drag_end=None):
        super().__init__(parent, background="#13202c", highlightthickness=0, takefocus=True)
        self.tk.call("proc", "::variant_b_draw_mesh", ("canvas", "triangles"), DRAW_MESH)
        self.tk.call("proc", "::variant_b_retint_mesh", ("canvas", "changes"), RETINT_MESH)
        self.model = None
        self.faces = []
        self.motion_faces = []
        self.owners = {}
        self.joints = {}
        self.values = {}
        self.active = set()
        self.axis_overlay = None
        self.reference_overlay = None
        self.size_mm = None
        self.reduced = False
        self.angle = DEFAULT_ANGLE
        self.center = (0, 0, 0)
        self.span = 100
        self.zoom = 1
        self.offset = (0, 0)
        self.press = None
        self.dragged = False
        self.drag_joint = None
        self.pending = None
        self.detail_timer = None
        self.interacting = False
        self.pick_data = {}
        self.on_pick = on_pick
        self.on_joint_pick = on_joint_pick
        self.on_joint_drag = on_joint_drag
        self.on_joint_drag_end = on_joint_drag_end
        self.marks = ()
        self.selected_joint = None
        self.dimensions = ()
        self.overall_dimensions = ()
        self.complete_dimensions = False
        self.dimension_pick_data = {}
        self.focused_dimension = None
        self.measure_view = None
        self.joint_pick_data = {}
        self.face_joints = {}
        self.mesh_key = None
        self.mesh_styles = {}
        self.gl = None
        self.on_gl_error = on_gl_error
        self.gl_job = None
        self.bind("<Configure>", self.request_interactive)
        for button in (1, 2, 3):
            self.bind(f"<ButtonPress-{button}>", self.press_pointer)
            self.bind(f"<B{button}-Motion>", self.move_pointer)
            self.bind(f"<ButtonRelease-{button}>", self.release_pointer)
        self.bind("<MouseWheel>", self.wheel)
        self.bind("<Shift-MouseWheel>", self.wheel_pan)
        for button, steps in ((4, 1), (5, -1)):
            self.bind(f"<Button-{button}>",
                      lambda event, n=steps: self.zoom_at(event.x, event.y, n))
            self.bind(f"<Shift-Button-{button}>",
                      lambda _event, n=steps: self.pan_by(36*n, 0))
        self.bind("<KeyPress-f>", self.fit)
        self.bind("<KeyPress-F>", self.fit)
        self.bind("<Escape>", self.leave_dimension)

    def load(self, model, prepared=None):
        self.press = self.drag_joint = None
        self.delete("all")
        self.pick_data = {}
        self.joint_pick_data = {}
        self.mesh_key = None
        self.model = model
        self.faces, self.motion_faces, self.center, self.span, self.reduced, self.size_mm = (
            prepared if prepared is not None else prepare_view(model))
        self.overall_dimensions = overall_dimensions(self.center, self.size_mm)
        if self.gl is not None:
            try:
                self.gl.load(model)
            except Exception as error:
                self.gl_failed(error)
        self.fit()

    def set_opengl(self, enabled):
        if self.gl_job is not None:
            self.after_cancel(self.gl_job)
            self.gl_job = None
        if enabled and self.gl is None and self.model is not None:
            self.gl_job = self.after_idle(self.start_opengl)
        elif not enabled and self.gl is not None:
            self.gl.close()
            self.gl = None
            self.mesh_key = None
            self.request_draw()

    def start_opengl(self):
        self.gl_job = None
        if not self.winfo_viewable():
            self.gl_job = self.after(30, self.start_opengl)
            return
        children = set(self.winfo_children())
        try:
            from gl_scene import GLScene

            self.gl = GLScene(self)
            self.gl.load(self.model)
            self.delete("mesh")
            self.pick_data = {}
            self.mesh_styles = {}
            self.mesh_key = None
        except Exception as error:
            self.gl_failed(error)
            for child in set(self.winfo_children()) - children:
                child.destroy()
        self.request_draw()

    def gl_failed(self, error):
        self.set_opengl(False)
        if self.on_gl_error is not None:
            self.on_gl_error(error)

    def fit(self, _event=None):
        self.focused_dimension = self.measure_view = None
        self.zoom = 1
        self.offset = (0, 0)
        self.angle = DEFAULT_ANGLE
        self.end_navigation()

    def leave_dimension(self, _event=None):
        if self.measure_view is not None:
            self.angle, self.zoom, self.offset = self.measure_view
            self.focused_dimension = self.measure_view = None
            self.request_interactive()

    def base_scale(self, width, height):
        scale = min(width, height) * .77 / self.span
        if self.size_mm is None:
            return scale
        # Bound the model's projected box in the reset view. Keep this scale
        # while orbiting so that turning the camera does not also zoom it.
        x, y, z = self.size_mm
        yaw, pitch = DEFAULT_ANGLE
        projected_width = x * abs(math.cos(yaw)) + y * abs(math.sin(yaw))
        projected_height = ((x * abs(math.sin(yaw)) + y * abs(math.cos(yaw)))
                            * abs(math.sin(pitch)) + z * abs(math.cos(pitch)))
        return min(scale, width * .88 / max(1, projected_width),
                   height * .88 / max(1, projected_height))

    def focus_dimension(self, dimension):
        if dimension == self.focused_dimension:
            self.leave_dimension()
            return
        if self.measure_view is None:
            self.measure_view = self.angle, self.zoom, self.offset
        self.focused_dimension = dimension
        yaw, pitch = self.angle
        dx, dy, dz = (b-a for a, b in zip(dimension.start, dimension.end))
        projected = math.hypot(dx*math.cos(yaw)-dy*math.sin(yaw),
                               dz*math.cos(pitch) - (dx*math.sin(yaw)+dy*math.cos(yaw))*math.sin(pitch))
        span = math.hypot(dx, dy, dz)
        if span > 0 and projected < .25*span:
            # Use a view that makes a line aligned with the old view direction visible.
            yaw, pitch = math.atan2(-dy, dx), -.35
            self.angle = yaw, pitch
            projected = span
        width, height = self.winfo_width(), self.winfo_height()
        base_scale = self.base_scale(width, height)
        self.zoom = min(6, max(1, min(width, height)*.30/(base_scale*max(1, projected))))
        scale = base_scale * self.zoom
        x, y, z = ((a+b)/2-c for a, b, c in zip(dimension.start, dimension.end, self.center))
        u = x*math.cos(yaw)-y*math.sin(yaw)
        v = z*math.cos(pitch)-(x*math.sin(yaw)+y*math.cos(yaw))*math.sin(pitch)
        self.offset = -scale*u, scale*v
        self.request_interactive()

    def press_pointer(self, event):
        if self.model is None:
            return
        (self.gl.surface if self.gl is not None else self).focus_set()
        pan = event.num == 2 or bool(event.state & 0x0001)
        self.press = (event.x, event.y, pan)
        self.dragged = False
        self.drag_joint = None
        if event.num == 1 and not pan and self.on_joint_drag is not None:
            for item in reversed(self.find_overlapping(event.x, event.y, event.x, event.y)):
                child = self.joint_pick_data.get(item)
                if child in self.joints:
                    self.drag_joint = child
                    break

    def move_pointer(self, event):
        if self.press is None:
            return
        x, y, pan = self.press
        dx, dy = event.x - x, event.y - y
        if not self.dragged and dx*dx + dy*dy < DRAG_THRESHOLD**2:
            return
        first_move = not self.dragged
        self.dragged = True
        self.press = (event.x, event.y, pan)
        if self.drag_joint is not None:
            joint = self.joints.get(self.drag_joint)
            if joint is not None and (dx or dy):
                delta = self.joint_drag_delta(joint, dx, dy)
                self.on_joint_drag(joint.child, delta, first_move)
            return
        if pan:
            self.pan_by(dx, dy)
        else:
            yaw, pitch = self.angle
            limit = math.pi / 2 - .015
            self.angle = (math.remainder(yaw + dx*.009, math.tau),
                          min(limit, max(-limit, pitch + dy*.009)))
            self.request_interactive()

    def release_pointer(self, event):
        if self.press is None:
            return
        self.move_pointer(event)
        if self.dragged and self.drag_joint is not None and self.on_joint_drag_end is not None:
            self.on_joint_drag_end()
        self.press = self.drag_joint = None
        if not self.dragged and event.num == 1:
            self.pick(event)

    def joint_drag_delta(self, joint, dx, dy):
        if joint.kind == "revolute":
            return dx * .0125
        origin = pose_point(joint.parent, self.joints, self.values, (0, 0, 0))
        end = pose_point(joint.parent, self.joints, self.values, joint.axis)
        x, y, z = (b-a for a, b in zip(origin, end))
        yaw, pitch = self.angle
        cy, sy = math.cos(yaw), math.sin(yaw)
        u = x*cy - y*sy
        v = (x*sy + y*cy)*math.sin(pitch) - z*math.cos(pitch)
        length = u*u + v*v
        scale = self.base_scale(self.winfo_width(), self.winfo_height()) * self.zoom
        if length < .06:
            return -dy / scale
        return (dx*u + dy*v) / (scale*length)

    def wheel(self, event):
        # The Windows wheel event can carry a fraction of a 120-unit detent.
        self.zoom_at(event.x, event.y, event.delta / 120)

    def wheel_pan(self, event):
        self.pan_by(36 * event.delta / 120, 0)

    def zoom_at(self, x, y, steps):
        if not self.model or not steps:
            return
        new_zoom = min(15, max(.12, self.zoom * 1.15**max(-4, min(4, steps))))
        ratio = new_zoom / self.zoom
        ox = x - self.winfo_width() / 2
        oy = y - self.winfo_height() / 2
        self.offset = (ox + (self.offset[0] - ox)*ratio,
                       oy + (self.offset[1] - oy)*ratio)
        self.zoom = new_zoom
        self.request_interactive()

    def pan_by(self, dx, dy):
        if self.model:
            self.offset = (self.offset[0] + dx, self.offset[1] + dy)
            self.request_interactive()

    def request_draw(self, _event=None):
        if self.pending is None:
            self.pending = self.after(16, self.draw)

    def request_interactive(self, _event=None):
        self.interacting = True
        if self.detail_timer is not None:
            self.after_cancel(self.detail_timer)
        self.detail_timer = self.after(IDLE_DETAIL_MS, self.end_navigation)
        self.request_draw()

    def end_navigation(self):
        if self.detail_timer is not None:
            self.after_cancel(self.detail_timer)
            self.detail_timer = None
        self.interacting = False
        self.request_draw()

    def stop_draw(self):
        self.cancel_frame()
        if self.detail_timer is not None:
            self.after_cancel(self.detail_timer)
            self.detail_timer = None
        if self.gl_job is not None:
            self.after_cancel(self.gl_job)
            self.gl_job = None
        if self.gl is not None:
            self.gl.close()
            self.gl = None

    def cancel_frame(self):
        if self.pending is not None:
            self.after_cancel(self.pending)
            self.pending = None

    def draw(self):
        self.cancel_frame()
        self.delete("!mesh")
        width, height = self.winfo_width(), self.winfo_height()
        self.joint_pick_data = {}
        self.dimension_pick_data = {}
        self.face_joints = {}
        if not self.model:
            self.create_text(width/2, height/2, fill="#c5d4df",
                             font=("Segoe UI", 14), text="STEP-Datei öffnen")
            return

        if (self.focused_dimension is not None
                and self.focused_dimension not in (*self.overall_dimensions, *self.dimensions)):
            self.leave_dimension()

        yaw, pitch = self.angle
        cy, sy = math.cos(yaw), math.sin(yaw)
        cp, sp = math.cos(pitch), math.sin(pitch)
        scale = self.base_scale(width, height) * self.zoom
        sx, sy_screen = width/2 + self.offset[0], height/2 + self.offset[1]
        cx, cy_world, cz = self.center

        def camera(point):
            x, y, z = point
            x -= cx
            y -= cy_world
            z -= cz
            u, depth = x*cy-y*sy, x*sy+y*cy
            return sx+scale*u, sy_screen-scale*(z*cp-depth*sp), depth*cp+z*sp

        moving = any(self.values.values())
        fast = self.interacting and self.motion_faces is not self.faces
        for mark in self.marks:
            for face_id in mark.faces:
                key = (mark.occurrence, face_id)
                if key not in self.face_joints or mark.child == self.selected_joint:
                    self.face_joints[key] = mark.child
        key = (width, height, self.angle, self.zoom, self.offset, fast)
        if moving:
            key += (tuple(self.values.items()), tuple(self.joints.items()), tuple(self.owners.items()))
        if self.gl is not None:
            try:
                face_colors = {}
                for (occurrence, face), joint in self.face_joints.items():
                    shade = SELECTED_JOINT_COLOR if joint == self.selected_joint else JOINT_COLOR
                    face_colors.setdefault(occurrence, {})[face] = shade
                moved = self.gl.update_model(self.owners, self.active, self.body_colors(),
                                             self.joints, self.values, face_colors)
                self.gl.update_camera(self.center, self.span, self.angle, scale, self.offset,
                                      width, height, moved)
                camera = self.gl.camera_point
                fast = False
            except Exception as error:
                self.gl_failed(error)
                return
        elif key != self.mesh_key:
            self.draw_mesh(camera, width, height, scale, moving, fast)
            self.mesh_key = key
        else:
            self.retint_mesh()

        overlay = self.reference_overlay or self.axis_overlay
        if overlay is not None and not moving and self.focused_dimension is None:
            pivot, axis = overlay
            color = JOINT_COLOR if self.reference_overlay else "#fce28a"
            end = tuple(p + a*self.span*.20 for p, a in zip(pivot, axis))
            start = tuple(p - a*self.span*.20 for p, a in zip(pivot, axis))
            self.create_line(*camera(start)[:2], *camera(end)[:2], fill=color,
                             width=2, arrow="none" if self.reference_overlay else "last")
            x, y = camera(pivot)[:2]
            self.create_oval(x-4, y-4, x+4, y+4, fill=color, outline="")
        dimension_labels = self.draw_dimensions(camera, width, height)
        if self.focused_dimension is None:
            self.draw_joint_marks(camera, moving, width, height, dimension_labels)
        drag_hint = ("Gelenkschild ziehen: Drehung waagerecht · Schub entlang der sichtbaren Achse\n"
                     if self.marks and self.on_joint_drag is not None else "")
        self.create_text(13, 12, anchor="nw", width=max(50, width-26), fill="#bbcbd8",
                         text=("Maß im Fokus · erneut anklicken oder Esc für die vorherige Ansicht"
                               if self.focused_dimension else
                               drag_hint + "Ansicht ziehen: drehen · Umschalt-Ziehen: verschieben\n"
                               "Maß anklicken: hervorheben und heranzoomen · F: einpassen"))
        if moving or (self.gl is None and (self.reduced or fast)):
            notes = []
            if moving:
                notes.append("Maße beziehen sich auf die CAD-Nullstellung.")
            if self.gl is None and (fast or self.reduced):
                notes.append("Vorschau: vereinfachtes Netz" if fast else "Anzeige vereinfacht")
            self.create_text(13, height-15, anchor="sw", fill="#bbcbd8",
                             text=" · ".join(notes))
        if self.gl is not None:
            try:
                self.gl.draw_annotations(self)
                self.gl.redraw()
            except Exception as error:
                self.gl_failed(error)

    def body_colors(self):
        return {key: PALETTE[i % len(PALETTE)]
                for i, key in enumerate(dict.fromkeys(self.owners.values()))}

    def mesh_color(self, style, colors):
        identifier, face_id, level = style
        joint = self.face_joints.get((identifier, face_id))
        if joint is not None:
            color = SELECTED_JOINT_COLOR if joint == self.selected_joint else JOINT_COLOR
        elif identifier in self.active:
            color = "#ebc16c"
        else:
            color = colors.get(self.owners.get(identifier), "#536a7a")
        return color if level is None else shades(color)[level]

    def retint_mesh(self):
        colors = self.body_colors()
        changes = []
        for style, (tint, items) in self.mesh_styles.items():
            color = self.mesh_color(style, colors)
            if color != tint:
                self.mesh_styles[style] = color, items
                changes.extend((color, tuple(items)))
        if changes:
            self.tk.call("::variant_b_retint_mesh", self._w, tuple(changes))

    def draw_mesh(self, camera, width, height, scale, moving, fast):
        layers = []
        styles = {}
        colors = self.body_colors()
        for identifier, part in self.motion_faces if fast else self.faces:
            body = self.owners.get(identifier)
            cache = {}

            def project(point):
                if point not in cache:
                    xyz = pose_point(body, self.joints, self.values, point) if moving else point
                    cache[point] = camera(xyz)
                return cache[point]

            for face, va, vb, vc in part:
                a, b, c = project(va), project(vb), project(vc)
                ax, ay = b[0]-a[0], b[1]-a[1]
                bx, by = c[0]-a[0], c[1]-a[1]
                area = ax*by-ay*bx
                if abs(area) < (.35 if fast else .06):
                    continue
                if (min(a[0], b[0], c[0]) > width or max(a[0], b[0], c[0]) < 0
                        or min(a[1], b[1], c[1]) > height or max(a[1], b[1], c[1]) < 0):
                    continue
                level = None
                if not fast:
                    # Use common world units for all three components of the face normal.
                    az, bz = scale*(b[2]-a[2]), scale*(c[2]-a[2])
                    nx, ny = ay*bz-az*by, az*bx-ax*bz
                    cosine = abs((.2*nx - .35*ny + .91*area) / math.hypot(nx, ny, area))
                    level = min(63, int(cosine*63 + .5))
                style = identifier, id(face) if face.axis is not None else None, level
                if style not in styles:
                    styles[style] = self.mesh_color(style, colors), []
                layers.append(((a[2]+b[2]+c[2])/3, style, a[:2]+b[:2]+c[:2], face))
        layers.sort(key=lambda row: -row[0])
        coordinates = tuple(value for _, style, polygon, _ in layers
                            for value in (styles[style][0], *polygon))
        self.delete("mesh")
        items = self.tk.call("::variant_b_draw_mesh", self._w, coordinates)
        self.pick_data = {}
        for item, (_, style, _, face) in zip(self.tk.splitlist(items), layers):
            identifier = int(item)
            self.pick_data[identifier] = style[0], face
            styles[style][1].append(identifier)
        self.mesh_styles = styles

    def draw_dimensions(self, camera, width, height):
        boxes = []
        visible = ((self.focused_dimension,) if self.focused_dimension is not None
                   else (*self.overall_dimensions, *self.dimensions))
        for dimension in visible:
            ax, ay = camera(dimension.start)[:2]
            bx, by = camera(dimension.end)[:2]
            dx, dy = bx-ax, by-ay
            length = math.hypot(dx, dy)
            focused = dimension == self.focused_dimension
            if (dimension.name.startswith("Δ") and abs(dimension.value) < .1
                    and not self.complete_dimensions and not focused):
                continue
            shade = DIMENSION_FOCUS if focused else DIMENSION_COLOR
            items = []
            nx, ny = (-dy/length, dx/length) if length >= 6 else (0, -1)
            overall = dimension.name.startswith("Gesamt")
            if overall:
                distance = 25
                cx, cy = camera(self.center)[:2]
                side = 1 if (ax+bx-2*cx)*nx + (ay+by-2*cy)*ny > 0 else -1
            elif dimension.name in {"H", "ΔZ"}:
                distance = 36 if dimension.name == "H" else 25
                side = (1 if nx >= 0 else -1) * (1 if dimension.name == "H" else -1)
            else:
                distance = 20 if dimension.name == "ΔX" else 31
                side = 1 if ny < 0 else -1
            ox, oy = nx*distance*side, ny*distance*side
            a, b = (ax+ox, ay+oy), (bx+ox, by+oy)
            for x, y in ((ax, ay), (bx, by)):
                items.extend(self.measure_stroke((x, y, x+ox*1.13, y+oy*1.13), shade,
                                                 2 if focused else 1.5, dash=(3, 3)))
                if focused:
                    items.append(self.create_oval(x-4, y-4, x+4, y+4, fill=shade,
                                                  outline=DIMENSION_SHADOW, tags=("dimension",)))
            if length >= 6:
                items.extend(self.measure_stroke((*a, *b), shade, 3 if focused else 2,
                                                 arrow="both", arrowshape=(7, 10, 4)))
            label = {"H": "Höhe", "ΔX": "Versatz X", "ΔY": "Versatz Y",
                     "ΔZ": "Versatz Z"}.get(dimension.name, dimension.name)
            x, y = (a[0]+b[0])/2, (a[1]+b[1])/2
            value = readable_mm(dimension.value, 1 if overall else 3)
            background, text = self.draw_label(x, y, f"{label} {value}", shade, "dimension")
            left, top, right, bottom = self.bbox(background)
            shift_x = max(8-left, min(0, width-8-right))
            shift_y = max(48-top, min(0, height-31-bottom))
            for offset in (0, -23, 23, -46, 46, -69, 69, -92, 92):
                placed = top+shift_y+offset, bottom+shift_y+offset
                if (placed[0] >= 48 and placed[1] <= height-31
                        and not any(left+shift_x < x1+4 and x0-4 < right+shift_x
                                    and placed[0] < y1+3 and y0-3 < placed[1]
                                    for x0, y0, x1, y1 in boxes)):
                    shift_y += offset
                    break
            if shift_x or shift_y:
                for item in (background, text):
                    self.move(item, shift_x, shift_y)
                lines = self.measure_stroke((x, y, x+shift_x, y+shift_y), shade, 1.5)
                for line in lines:
                    self.tag_lower(line, background)
                items.extend(lines)
            for item in (*items, background, text):
                self.dimension_pick_data[item] = dimension
            boxes.append(self.bbox(background))
        return boxes

    def measure_stroke(self, points, shade, width, **style):
        outline = self.create_line(*points, fill=DIMENSION_SHADOW, width=width+3,
                                   tags=("dimension",))
        line = self.create_line(*points, fill=shade, width=width, tags=("dimension",), **style)
        return outline, line

    def draw_label(self, x, y, label, color, tag, anchor="center"):
        text = self.create_text(x, y, anchor=anchor, text=label, fill=color,
                                font=("Segoe UI", 10, "bold"), tags=(tag,))
        x0, y0, x1, y1 = self.bbox(text)
        background = self.create_rectangle(x0-4, y0-2, x1+4, y1+2, fill="#172735",
                                           outline=color, tags=(tag,))
        self.tag_lower(background, text)
        return background, text

    def draw_joint_marks(self, camera, moving, width, height, boxes):
        for mark in self.marks:
            point = pose_point(mark.frame, self.joints, self.values, mark.point) if moving else mark.point
            x, y = camera(point)[:2]
            if not 0 <= x <= width or not 0 <= y <= height:
                continue
            color = SELECTED_JOINT_COLOR if mark.child == self.selected_joint else JOINT_COLOR
            tx = max(45, min(width-45, x-45))
            ty = max(63, min(height-40, y-33))
            label = self.draw_label(tx, ty, f"Gelenk {mark.child[5:]}", color, "joint")
            left, top, right, bottom = self.bbox(label[0])
            shift = 0
            for offset in (0, -25, 25, -50, 50, -75, 75, -100, 100):
                if (top+offset >= 50 and bottom+offset <= height-25
                        and not any(left < x1+4 and x0-4 < right
                                    and top+offset < y1+4 and y0-4 < bottom+offset
                                    for x0, y0, x1, y1 in boxes)):
                    shift = offset
                    break
            for item in label:
                self.move(item, 0, shift)
            boxes.append(self.bbox(label[0]))
            line = self.create_line(x, y, tx, ty+shift, fill=color, dash=(3, 3), tags=("joint",))
            self.tag_lower(line, label[0])
            spot = self.create_oval(x-5, y-5, x+5, y+5, fill="#172735", outline=color,
                                    width=2, tags=("joint",))
            for item in (spot, *label):
                self.joint_pick_data[item] = mark.child

    def pick(self, event):
        if self.model is None:
            return
        moving = any(self.values.values())
        overlaps = self.find_overlapping(event.x-3, event.y-3, event.x+3, event.y+3)
        for item in reversed(overlaps):
            dimension = self.dimension_pick_data.get(item)
            if dimension is not None:
                self.focus_dimension(dimension)
                return
        for item in reversed(self.find_overlapping(event.x, event.y, event.x, event.y)):
            if item in self.joint_pick_data and self.on_joint_pick:
                self.on_joint_pick(self.joint_pick_data[item])
                return
            if item in self.pick_data:
                if self.pick_face(self.pick_data[item], event, moving):
                    return
                break
        if self.gl is not None:
            hit = self.gl.face_at(event.x, event.y)
            if hit is not None and self.pick_face(hit, event, moving):
                return
        if moving:
            self.on_pick(None, None)

    def pick_face(self, hit, event, moving):
        key, face = hit
        joint = self.face_joints.get((key, id(face)))
        if joint and self.on_joint_pick:
            self.on_joint_pick(joint)
        elif not moving:
            self.on_pick(key, face, additive=bool(event.state & 0x0004))
        else:
            return False
        return True

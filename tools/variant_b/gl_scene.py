"""Retained OCCT scene in a native Tk child window."""
from collections import defaultdict
from functools import lru_cache
from importlib.util import find_spec
import math
from pathlib import Path
import sys
import tkinter as tk

from OCP.AIS import AIS_ColoredShape, AIS_InteractiveContext, AIS_Shape, AIS_TextLabel
from OCP.Aspect import Aspect_DisplayConnection, Aspect_IS_SOLID, Aspect_TOL_SOLID, Aspect_TOTP_LEFT_UPPER
from OCP.Font import Font_FontMgr
from OCP.Graphic3d import (
    Graphic3d_ArrayOfSegments, Graphic3d_ArrayOfTriangles, Graphic3d_AspectFillArea3d,
    Graphic3d_AspectLine3d, Graphic3d_Camera, Graphic3d_DiagnosticInfo_Device, Graphic3d_Group,
    Graphic3d_Structure, Graphic3d_TMF_2d,
    Graphic3d_TransformPers, Graphic3d_TypeOfShadingModel_Unlit, Graphic3d_ZLayerId_TopOSD,
)
from OCP.OpenGl import OpenGl_GraphicDriver
from OCP.Quantity import Quantity_Color, Quantity_TOC_sRGB
from OCP.TCollection import TCollection_ExtendedString
from OCP.TopAbs import TopAbs_FACE
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.V3d import V3d_Viewer
from OCP.collections import IndexedDataMap_TCollection_AsciiString_TCollection_AsciiString, Vec2_int
from OCP.gp import gp_Dir, gp_Pnt, gp_Trsf
from OCP.Graphic3d import Graphic3d_HTA_LEFT, Graphic3d_VTA_TOP

from model import pose_point


@lru_cache(maxsize=64)
def color(value):
    rgb = tuple(int(value[i:i+2], 16)/255 for i in (1, 3, 5))
    return Quantity_Color(*rgb, Quantity_TOC_sRGB)


@lru_cache(maxsize=1)
def overlay_font():
    spec = find_spec("matplotlib")
    if spec is not None and spec.origin is not None:
        path = Path(spec.origin).parent / "mpl-data/fonts/ttf/DejaVuSans.ttf"
        manager = Font_FontMgr.GetInstance_s()
        font = manager.CheckFont(str(path)) if path.is_file() else None
        if font is not None:
            manager.RegisterFont(font, True)
            return font.FontName().ToCString()
    return "Arial"


def occt_transform(rows):
    transform = gp_Trsf()
    transform.SetValues(*(value for row in rows for value in row))
    return transform


def body_matrix(body, joints, values):
    origin = pose_point(body, joints, values, (0, 0, 0))
    basis = [pose_point(body, joints, values, v) for v in ((1, 0, 0), (0, 1, 0), (0, 0, 1))]
    return tuple((*(v[i]-origin[i] for v in basis), origin[i]) for i in range(3))


class GLScene:
    def __init__(self, canvas):
        self.canvas = canvas
        self.surface = tk.Frame(canvas, background="#13202c", takefocus=True)
        self.surface.place(relwidth=1, relheight=1)
        self.surface.bindtags((str(self.surface), str(canvas), *canvas.bindtags()[1:]))
        self.surface.bind("<Expose>", canvas.request_draw)
        self.native_id = self.surface.winfo_id()
        # Flush Tk's connection before OCCT queries the child from its own connection.
        self.surface.update()
        if not self.surface.winfo_viewable():
            self.surface.destroy()
            raise RuntimeError("Das OpenGL-Fenster ist noch nicht sichtbar.")
        self.connection = Aspect_DisplayConnection()
        self.driver = OpenGl_GraphicDriver(self.connection)
        self.viewer = V3d_Viewer(self.driver)
        self.viewer.SetDefaultLights()
        self.viewer.SetLightOn()
        self.context = AIS_InteractiveContext(self.viewer)
        self.view = self.viewer.CreateView()

        if sys.platform == "win32":
            import ctypes
            from OCP.WNT import WNT_Window

            capsule = ctypes.pythonapi.PyCapsule_New
            capsule.restype = ctypes.py_object
            capsule.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_void_p]
            self.native_handle = capsule(self.native_id, None, None)
            self.window = WNT_Window(self.native_handle)
        else:
            from OCP.Xw import Xw_Window

            self.window = Xw_Window(self.connection, self.native_id)
        self.view.SetWindow(self.window)
        self.view.SetBackgroundColor(color("#13202c"))
        self.camera = self.view.Camera()
        self.camera.SetProjectionType(Graphic3d_Camera.Projection_e.Projection_Orthographic)
        self.view.Redraw()
        info = IndexedDataMap_TCollection_AsciiString_TCollection_AsciiString()
        self.view.DiagnosticInformation(info, Graphic3d_DiagnosticInfo_Device)
        self.device = info.FindFromKey("GLdevice").ToCString() if info.Contains("GLdevice") else ""
        software = ("llvmpipe", "softpipe", "swrast", "gdi generic", "software rasterizer")
        if self.device and not any(name in self.device.lower() for name in software):
            self.view.ChangeRenderingParams().NbMsaaSamples = 4
        self.overlay = Graphic3d_Structure(self.viewer.StructureManager())
        self.overlay.SetZLayer(Graphic3d_ZLayerId_TopOSD)
        self.overlay.SetTransformPersistence(self.screen_transform(0, 0))
        self.objects = {}
        self.face_map = {}
        self.labels = []
        self.last_camera = self.last_pose = None
        self.overlay_key = None
        self.colors = {}
        self.poses = {}
        self.highlights = {}
        self.model = None

    @staticmethod
    def screen_transform(x, y):
        return Graphic3d_TransformPers(Graphic3d_TMF_2d, Aspect_TOTP_LEFT_UPPER,
                                       Vec2_int(round(x), round(y)))

    def load(self, model):
        self.context.RemoveAll(False)
        self.objects.clear()
        self.face_map.clear()
        self.colors.clear()
        self.poses.clear()
        self.highlights.clear()
        self.labels.clear()
        self.last_camera = self.last_pose = self.overlay_key = None
        self.model = model
        mode = AIS_Shape.SelectionMode_s(TopAbs_FACE)
        for key, row in model.occurrences.items():
            definition = row["definition"]
            if definition is None:
                continue
            obj = AIS_ColoredShape(model.shapes[definition])
            placement = occt_transform(row["placement_mm"])
            obj.SetLocalTransformation(placement)
            self.context.Display(obj, 1, mode, False)
            self.objects[key] = (obj, placement, definition)
            if definition not in self.face_map:
                known = {face.topology_index: face for face in model.definitions[definition]}
                explorer = TopExp_Explorer(obj.Shape(), TopAbs_FACE)
                records = []
                index = 0
                while explorer.More():
                    if index in known:
                        records.append((explorer.Current(), known[index]))
                    explorer.Next()
                    index += 1
                self.face_map[definition] = records

    def update_model(self, owners, active, body_colors, joints, values, face_colors):
        pose = tuple(values.items()), tuple(joints.items()), tuple(owners.items())
        moved = pose != self.last_pose
        transforms = {}
        for key, (obj, placement, definition) in self.objects.items():
            body = owners.get(key)
            shade = "#ebc16c" if key in active else body_colors.get(body, "#536a7a")
            if self.colors.get(key) != shade:
                self.context.SetColor(obj, color(shade), False)
                self.colors[key] = shade
            if moved:
                if body not in transforms:
                    matrix = body_matrix(body, joints, values)
                    transforms[body] = matrix, occt_transform(matrix)
                matrix, transform = transforms[body]
                if self.poses.get(key) != matrix:
                    self.context.SetLocation(obj, TopLoc_Location(transform.Multiplied(placement)))
                    self.poses[key] = matrix
            current = face_colors.get(key, {})
            previous = self.highlights.get(key, {})
            if previous != current:
                for source, face in self.face_map[definition]:
                    identity = id(face)
                    if identity in current:
                        obj.SetCustomColor(source, color(current[identity]))
                    elif identity in previous:
                        obj.UnsetCustomAspects(source, True)
                self.highlights[key] = current
                self.context.Redisplay(obj, False)
        self.last_pose = pose
        return moved

    def update_camera(self, center, span, angle, scale, offset, width, height, moved):
        key = (center, span, angle, scale, offset, width, height)
        if key != self.last_camera:
            self.window.DoResize()
            self.view.MustBeResized()
            yaw, pitch = angle
            cy, sy = math.cos(yaw), math.sin(yaw)
            cp, sp = math.cos(pitch), math.sin(pitch)
            forward = (sy*cp, cy*cp, sp)
            right = (cy, -sy, 0)
            up = (-sy*sp, -cy*sp, cp)
            dx, dy = offset
            at = tuple(c - dx/scale*r + dy/scale*u for c, r, u in zip(center, right, up))
            eye = tuple(p - 3*span*f for p, f in zip(at, forward))
            self.camera.SetEyeAndCenter(gp_Pnt(*eye), gp_Pnt(*at))
            self.camera.SetUp(gp_Dir(*up))
            self.camera.SetScale(height/scale)
            self.last_camera = key
            moved = True
        if moved:
            self.view.ZFitAll()

    def camera_point(self, point):
        return self.view.Convert(*map(float, point))

    def face_at(self, x, y):
        self.context.MoveTo(x, y, self.view, False)
        if not self.context.HasDetected():
            return None
        obj = self.context.DetectedInteractive()
        owner = self.context.DetectedOwner()
        for key, (candidate, _, definition) in self.objects.items():
            if obj == candidate and hasattr(owner, "Shape"):
                picked = owner.Shape()
                # Entity owners may have the occurrence location on the selected face.
                partners = []
                for source, face in self.face_map[definition]:
                    if source.IsSame(picked):
                        return key, face
                    if source.IsPartner(picked):
                        partners.append(face)
                if len(partners) == 1:
                    return key, partners[0]
                return None
        return None

    def draw_annotations(self, canvas):
        strokes, fills, texts = defaultdict(list), defaultdict(list), []
        for item in canvas.find_withtag("!mesh"):
            kind = canvas.type(item)
            points = canvas.coords(item)
            if kind == "text":
                left, top, _, _ = canvas.bbox(item)
                value = canvas.itemcget(item, "text")
                shade = canvas.itemcget(item, "fill")
                for line in value.splitlines():
                    texts.append((left, top, line, shade))
                    top += 16
            elif kind == "line":
                shade = canvas.itemcget(item, "fill")
                stroke = strokes[shade, float(canvas.itemcget(item, "width"))]
                points = list(zip(points[::2], points[1::2]))
                dashed = bool(canvas.itemcget(item, "dash"))
                for a, b in zip(points, points[1:]):
                    if dashed:
                        stroke.extend(dashes(a, b))
                    else:
                        stroke.extend((a, b))
                arrow = canvas.itemcget(item, "arrow")
                if arrow != "none":
                    _, arrow_length, arrow_width = map(float, canvas.tk.splitlist(
                        canvas.itemcget(item, "arrowshape")))
                if arrow in {"first", "both"}:
                    add_arrow(fills[shade], points[1], points[0], arrow_length, arrow_width)
                if arrow in {"last", "both"}:
                    add_arrow(fills[shade], points[-2], points[-1], arrow_length, arrow_width)
            elif kind in {"rectangle", "oval"}:
                x, y, r, b = points
                if kind == "rectangle":
                    edge = [(x, y), (r, y), (r, b), (x, b)]
                else:
                    edge = [((x+r)/2 + (r-x)/2*math.cos(i*math.tau/10),
                             (y+b)/2 + (b-y)/2*math.sin(i*math.tau/10)) for i in range(10)]
                fill = canvas.itemcget(item, "fill")
                if fill:
                    for j in range(1, len(edge)-1):
                        fills[fill].extend((edge[0], edge[j], edge[j+1]))
                outline = canvas.itemcget(item, "outline")
                if outline:
                    stroke = strokes[outline, 1.0]
                    for a, b in zip(edge, edge[1:] + edge[:1]):
                        stroke.extend((a, b))
        key = list(strokes.items()), list(fills.items()), texts
        if key == self.overlay_key:
            return
        self.overlay_key = key
        self.overlay.Clear()
        for (shade, width), points in strokes.items():
            self.add_primitives(Graphic3d_ArrayOfSegments, Graphic3d_AspectLine3d(color(shade),
                                Aspect_TOL_SOLID, max(1.0, width)), points)
        for shade, points in fills.items():
            aspect = Graphic3d_AspectFillArea3d()
            aspect.SetInteriorStyle(Aspect_IS_SOLID)
            aspect.SetInteriorColor(color(shade))
            aspect.SetShadingModel(Graphic3d_TypeOfShadingModel_Unlit)
            self.add_primitives(Graphic3d_ArrayOfTriangles, aspect, points)
        self.overlay.Display()
        self.update_labels(texts)

    def add_primitives(self, factory, aspect, points):
        if not points:
            return
        array = factory(len(points))
        for x, y in points:
            array.AddVertex(float(x), -float(y), 0.0)
        group = self.overlay.NewGroup()
        group.SetGroupPrimitivesAspect(aspect)
        Graphic3d_Group.AddPrimitiveArray(group, array)

    def update_labels(self, texts):
        while len(self.labels) > len(texts):
            self.context.Remove(self.labels.pop(), False)
        for i, (x, y, text, shade) in enumerate(texts):
            new = i == len(self.labels)
            label = AIS_TextLabel() if new else self.labels[i]
            label.SetZLayer(Graphic3d_ZLayerId_TopOSD)
            label.SetText(TCollection_ExtendedString(text, True))
            label.SetPosition(gp_Pnt(0, 0, 0))
            label.SetTransformPersistence(self.screen_transform(x, y))
            label.SetHJustification(Graphic3d_HTA_LEFT)
            label.SetVJustification(Graphic3d_VTA_TOP)
            label.SetHeight(14)
            label.SetFont(overlay_font())
            label.SetColor(color(shade))
            if new:
                self.context.Display(label, False)
                self.context.Deactivate(label)
                self.labels.append(label)
            else:
                self.context.Redisplay(label, False)

    def redraw(self):
        self.view.Redraw()

    def close(self):
        self.overlay.Erase()
        self.context.RemoveAll(False)
        self.view.Remove()
        self.overlay.Remove()
        self.surface.destroy()


def dashes(start, end):
    length = math.dist(start, end)
    if not length:
        return ()
    result = []
    for i in range(0, math.ceil(length), 6):
        result.extend(tuple(a + (b-a)*t/length for a, b in zip(start, end))
                      for t in (i, min(length, i+3)))
    return result


def add_arrow(points, penultimate, tip, arrow_length, half_width):
    dx, dy = (b-a for a, b in zip(penultimate, tip))
    length = math.hypot(dx, dy)
    if length < 2:
        return
    ux, uy = dx/length, dy/length
    x, y = tip
    base = x-arrow_length*ux, y-arrow_length*uy
    points.extend((tip, (base[0]+half_width*uy, base[1]-half_width*ux),
                   (base[0]-half_width*uy, base[1]+half_width*ux)))

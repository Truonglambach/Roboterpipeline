"""Read STEP assemblies and tessellate each definition exactly once with OCCT."""
from dataclasses import dataclass
import hashlib
from pathlib import Path


@dataclass(frozen=True)
class Face:
    axis: tuple | None
    vertices: tuple
    triangles: tuple
    topology_index: int | None = None


@dataclass
class Model:
    source: bytes
    sha256: str
    occurrences: dict
    definitions: dict
    shapes: dict
    unmeshed: dict


def xyz(point):
    return point.X(), point.Y(), point.Z()


def read_step(path, deflection=0.4):
    from OCP.BRep import BRep_Tool
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.BRepGProp import BRepGProp
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.GeomAbs import GeomAbs_Cylinder
    from OCP.GProp import GProp_GProps
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.STEPCAFControl import STEPCAFControl_Reader
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDataStd import TDataStd_Name
    from OCP.TDF import TDF_Label
    from OCP.collections import Sequence_TDF_Label
    from OCP.TDocStd import TDocStd_Document
    from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopLoc import TopLoc_Location
    from OCP.TopoDS import TopoDS
    from OCP.XCAFDoc import XCAFDoc_DocumentTool

    source = Path(path).read_bytes()
    document = TDocStd_Document(TCollection_ExtendedString("BinXCAF"))
    reader = STEPCAFControl_Reader()
    if reader.ReadFile(str(path)) != IFSelect_RetDone or not reader.Transfer(document):
        raise ValueError("Die STEP-Datei konnte nicht vollständig gelesen werden.")
    if not reader.ExternFiles().IsEmpty():
        raise ValueError("Bitte eine STEP-Datei mit eingebetteten Bauteilen exportieren.")
    if Path(path).read_bytes() != source:
        raise ValueError("Die STEP-Datei wurde während des Imports geändert.")
    tool = XCAFDoc_DocumentTool.ShapeTool_s(document.Main())
    definitions, occurrences, shapes, unmeshed = {}, {}, {}, {}

    def name(label):
        value = TDataStd_Name()
        if label.FindAttribute(TDataStd_Name.GetID_s(), value):
            return value.Get().ToExtString().strip()
        return ""

    def mesh(shape, key):
        BRepMesh_IncrementalMesh(shape, deflection, False, 0.35, True)
        explorer = TopExp_Explorer(shape, TopAbs_FACE)
        faces = []
        index = -1
        while explorer.More():
            index += 1
            face = TopoDS.Face(explorer.Current())
            surface = BRepAdaptor_Surface(face)
            axis = None
            if surface.GetType() == GeomAbs_Cylinder:
                cylinder = surface.Cylinder()
                axis = xyz(cylinder.Location()), xyz(cylinder.Axis().Direction()), cylinder.Radius()
            loc = TopLoc_Location()
            tri = BRep_Tool.Triangulation_s(face, loc)
            if tri is None or not tri.NbTriangles():
                BRepMesh_IncrementalMesh(face, deflection / 4, False, 0.20, False)
                tri = BRep_Tool.Triangulation_s(face, loc)
            if tri is None or not tri.NbTriangles():
                properties = GProp_GProps()
                BRepGProp.SurfaceProperties_s(face, properties)
                unmeshed.setdefault(key, []).append(properties.Mass())
                explorer.Next()
                continue
            nodes = range(1, tri.NbNodes() + 1)
            if loc.IsIdentity():
                vertices = tuple(xyz(tri.Node(j)) for j in nodes)
            else:
                placement = loc.Transformation()
                vertices = tuple(xyz(tri.Node(j).Transformed(placement)) for j in nodes)
            indices = [tuple(i - 1 for i in tri.Triangle(j).Get())
                       for j in range(1, tri.NbTriangles() + 1)]
            if face.Orientation() == TopAbs_REVERSED:
                indices = [(a, c, b) for a, b, c in indices]
            faces.append(Face(axis, vertices, tuple(indices), index))
            explorer.Next()
        if not faces:
            raise ValueError("Ein STEP-Bauteil enthält keine darstellbaren Flächen.")
        return tuple(faces)

    labels = {}

    def visit(label, identifier, parent, parent_pose):
        definition = TDF_Label()
        if not tool.GetReferredShape_s(label, definition):
            definition = label
        if definition.IsEqual(label):
            # The definition's intrinsic location is already part of GetShape().
            pose = parent_pose
        else:
            pose = parent_pose.Multiplied(tool.GetLocation_s(label))
        trsf = pose.Transformation()
        placement = [[trsf.Value(i, j) for j in range(1, 5)] for i in range(1, 4)]
        children = Sequence_TDF_Label()
        tool.GetComponents_s(definition, children)
        title = name(definition) or name(label) or identifier
        row = dict(name=title, instance_name=name(label), parent=parent,
                   placement_mm=placement, definition=None)
        occurrences[identifier] = row
        if children.Length():
            for i in range(1, children.Length() + 1):
                visit(children.Value(i), f"{identifier}.{i}", identifier, pose)
            return
        key = definition.Tag()
        # Tag is local to a parent. XDE shape definitions must be top-level.
        if key in labels and not labels[key].IsEqual(definition):
            raise ValueError("Nicht unterstützte verschachtelte Bauteildefinition.")
        if key not in labels:
            shape = tool.GetShape_s(definition)
            if shape.IsNull():
                raise ValueError(f"Fehlende Geometrie für {title}.")
            labels[key] = definition
            shapes[key] = shape
            definitions[key] = mesh(shape, key)
        row["definition"] = key

    roots = Sequence_TDF_Label()
    tool.GetFreeShapes(roots)
    for i in range(1, roots.Length() + 1):
        visit(roots.Value(i), str(i), None, TopLoc_Location())
    if not definitions:
        raise ValueError("Die STEP-Datei enthält keine Baugruppe oder Körper.")
    return Model(source, hashlib.sha256(source).hexdigest(), occurrences, definitions,
                 shapes, unmeshed)


def transform(placement, point, translate=True):
    return tuple(sum(row[j] * point[j] for j in range(3)) + (row[3] if translate else 0)
                 for row in placement)

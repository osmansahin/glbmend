#!/usr/bin/env python3
"""STEP (.step, .stp) to GLB: the way into glbmend for products that exist as CAD files.

    python step2glb.py part.step part.glb [--tolerance 0.05] [--angle 12] [--report report.json]

- Single parts and assemblies, with part names, placement, repeated parts and colours per part or face.
- Normals come from the exact CAD surface, so edges stay sharp and curves look round.
- The output is in metres with Y up, as glTF asks; units of the STEP file are converted.
- Prints how far the triangles are from the exact surface, measured, in millimetres.

Needs `pip install cadquery-ocp`. That package contains Open CASCADE (LGPL 2.1 with an exception);
glbmend itself neither needs it nor links it. Native SolidWorks files (.sldprt, .sldasm) cannot be read:
ask for "Save as, STEP AP214" or AP242.

Exit code 0: written. 1: an error. 3 with --strict: written, but something needs a look.
"""
import argparse
import json
import math
import os
import re
import struct
import sys


def label_list():
    try:
        from OCP.TDF import TDF_LabelSequence as kind
    except ImportError:  # Open CASCADE 8 keeps its lists elsewhere
        from OCP.collections import Sequence_TDF_Label as kind
    return kind()


def file_info():
    try:
        from OCP.TColStd import TColStd_IndexedDataMapOfStringString as kind
    except ImportError:
        from OCP.collections import IndexedDataMap_TCollection_AsciiString_TCollection_AsciiString as kind
    return kind()


def as_face(shape):
    from OCP.TopoDS import TopoDS
    return (TopoDS.Face_s if hasattr(TopoDS, "Face_s") else TopoDS.Face)(shape)


def load(path):
    """Reads a STEP file into an XCAF document (millimetres). Returns document, shape tool and notes."""
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.Interface import Interface_Static
    from OCP.STEPCAFControl import STEPCAFControl_Reader
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDocStd import TDocStd_Document
    from OCP.XCAFDoc import XCAFDoc_DocumentTool

    with open(path, "rb") as f:
        if b"ISO-10303-21" not in f.read(4096):
            raise RuntimeError("this is not a STEP file" + (": native SolidWorks files must be saved as STEP first" if path.lower().endswith((".sldprt", ".sldasm")) else ""))
    doc = TDocStd_Document(TCollection_ExtendedString("XmlOcaf"))
    XCAFDoc_DocumentTool.SetLengthUnit_s(doc, 0.001)
    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    reader.SetColorMode(True)
    reader.SetLayerMode(False)
    Interface_Static.SetCVal_s("xstep.cascade.unit", "MM")
    if reader.ReadFile(path) != IFSelect_RetDone:
        raise RuntimeError("the STEP file cannot be read")
    if not reader.Transfer(doc):
        raise RuntimeError("the STEP file holds nothing that can be transferred")
    return doc, XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())


def label_name(label):
    from OCP.TDataStd import TDataStd_Name

    n = TDataStd_Name()
    return n.Get().ToExtString() if label.FindAttribute(TDataStd_Name.GetID_s(), n) else ""


def explore(shape, kind):
    from OCP.TopExp import TopExp_Explorer

    e = TopExp_Explorer(shape, kind)
    while e.More():
        yield e.Current()
        e.Next()


def deviation(shape, accept, limit=20000):
    """Largest distance between the middle of a triangle and the exact surface; (distance, samples)."""
    from OCP.BRep import BRep_Tool
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.Extrema import Extrema_ExtPS
    from OCP.gp import gp_Pnt
    from OCP.TopAbs import TopAbs_FACE
    from OCP.TopLoc import TopLoc_Location

    faces = []
    for f in explore(shape, TopAbs_FACE):
        face = as_face(f)
        t = BRep_Tool.Triangulation_s(face, TopLoc_Location())
        if t is not None and t.HasUVNodes():
            faces.append((face, t))
    step = max(1, sum(t.NbTriangles() for _, t in faces) // limit)
    worst, count, k = 0.0, 0, 0
    for face, t in faces:
        surface = BRepAdaptor_Surface(face, False)
        place = TopLoc_Location()
        BRep_Tool.Triangulation_s(face, place)
        move = place.Transformation()
        for i in range(1, t.NbTriangles() + 1):
            k += 1
            if k % step:
                continue
            q = t.Triangle(i).Get()
            p = [t.Node(j).Transformed(move) for j in q]
            uv = [t.UVNode(j) for j in q]
            u, v = sum(a.X() for a in uv) / 3, sum(a.Y() for a in uv) / 3
            s, middle = surface.Value(u, v), [sum(c) / 3 for c in zip(*((a.X(), a.Y(), a.Z()) for a in p))]
            d = math.dist((s.X(), s.Y(), s.Z()), middle)
            if d > max(worst, accept):  # the same place in the surface's own coordinates need not be the closest one
                near = Extrema_ExtPS(gp_Pnt(*middle), surface, 1e-7, 1e-7)
                if near.IsDone():
                    d = min([d] + [math.sqrt(near.SquareDistance(j)) for j in range(1, near.NbExt() + 1)])
            worst, count = max(worst, d), count + 1
    return worst, count


def name_parts(doc):
    """Placeholders such as "=>[0:1:1:2]" and "SOLID" become the name of the product they belong to."""
    empty = re.compile(r"(=>)?\[[\d:]+\]|solid|compound|shell|compsolid|face|", re.IGNORECASE)
    nodes, meshes = doc.get("nodes", []), doc.get("meshes", [])
    todo = [(i, "part") for i in doc["scenes"][0]["nodes"]] if doc.get("scenes") else []
    while todo:
        i, above = todo.pop()
        node = nodes[i]
        mesh = meshes[node["mesh"]] if "mesh" in node else {}
        names = [n for n in (node.get("name", ""), mesh.get("name", "")) if not empty.fullmatch(n)]
        node["name"] = names[0] if names else above
        if mesh and empty.fullmatch(mesh.get("name", "")):
            mesh["name"] = node["name"]
        todo += [(c, node["name"]) for c in node.get("children", [])]


def finish_materials(path):
    """The writer leaves out how metallic a part is, and glTF then takes it for bare metal, nearly black
    in most viewers. Parts get a plain painted look instead, and a light grey where the file has no colour."""
    with open(path, "rb") as f:
        data = f.read()
    n = struct.unpack_from("<I", data, 12)[0]
    doc, rest = json.loads(data[20:20 + n]), data[20 + n:]
    for m in doc.get("materials", []):
        pbr = m.setdefault("pbrMetallicRoughness", {})
        pbr.setdefault("metallicFactor", 0.0)
        pbr.setdefault("roughnessFactor", 0.5)
    plain = [p for m in doc.get("meshes", []) for p in m["primitives"] if "material" not in p]
    if plain:
        doc.setdefault("materials", []).append({"name": "no colour in the file", "pbrMetallicRoughness": {"baseColorFactor": [0.55, 0.56, 0.58, 1.0], "metallicFactor": 0.0, "roughnessFactor": 0.5}})
        for p in plain:
            p["material"] = len(doc["materials"]) - 1
    name_parts(doc)
    meshes, place = [], {}
    for node in doc.get("nodes", []):  # a repeated part is stored once
        if "mesh" in node:
            mesh = doc["meshes"][node["mesh"]]
            node["mesh"] = place.setdefault(json.dumps(mesh, sort_keys=True), len(meshes))
            if node["mesh"] == len(meshes):
                meshes.append(mesh)
    doc["meshes"] = meshes
    text = json.dumps(doc, ensure_ascii=False, separators=(",", ":")).encode("utf-8")
    text += b" " * (-len(text) % 4)
    with open(path + ".part", "wb") as f:
        f.write(struct.pack("<4sII", b"glTF", 2, 20 + len(text) + len(rest)) + struct.pack("<I4s", len(text), b"JSON") + text + rest)
    os.replace(path + ".part", path)
    return {"parts": sum("mesh" in x for x in doc.get("nodes", [])), "different_parts": len(doc.get("meshes", [])),
            "triangles": sum(doc["accessors"][p["indices"]]["count"] // 3 for x in doc.get("nodes", []) if "mesh" in x for p in doc["meshes"][x["mesh"]]["primitives"]),
            "colours": len(doc.get("materials", [])) - bool(plain)}


def drop_loose_surfaces(tool):
    """AP242 files carry drawing planes, reference surfaces and coloured copies of faces next to the solids.
    Shown together with them, the copies flicker. Returns how many such pieces were left out."""
    from OCP.TDF import TDF_Label
    from OCP.TopAbs import TopAbs_FACE, TopAbs_SOLID

    held = []

    def solid(label):
        return next(explore(tool.GetShape_s(label), TopAbs_SOLID), None) is not None

    def surface(label):
        return next(explore(tool.GetShape_s(label), TopAbs_FACE), None) is not None

    def listed(get):
        q = label_list()
        get(q)
        held.append(q)  # the labels live in it
        return [q.Value(i) for i in range(1, q.Length() + 1)]

    roots = listed(tool.GetFreeShapes)
    if not any(solid(r) for r in roots):
        return 0
    dropped, todo = 0, [r for r in roots if solid(r)]
    while todo:
        assembly = todo.pop()
        if not tool.IsAssembly_s(assembly):
            continue
        for part in listed(lambda q: tool.GetComponents_s(assembly, q)):
            if solid(part):
                whole = TDF_Label()
                if tool.GetReferredShape_s(part, whole):
                    todo.append(whole)
            else:
                tool.RemoveComponent(part)  # its shape then stands alone and goes with the next loop
    while True:
        loose = [r for r in listed(tool.GetFreeShapes) if not solid(r)]
        for r in loose:
            dropped += surface(r)
            if not tool.RemoveShape(r, True):
                raise RuntimeError("the surfaces that belong to no solid cannot be left out; try --surfaces")
        if not loose:
            break
    tool.UpdateAssemblies()
    return dropped


def convert(source, target, tolerance=0.0, angle=12.0, surfaces=False):
    from OCP.Bnd import Bnd_Box
    from OCP.BRepBndLib import BRepBndLib
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.Message import Message_ProgressRange
    from OCP.RWGltf import RWGltf_CafWriter
    from OCP.RWMesh import RWMesh_CoordinateSystem_glTF, RWMesh_CoordinateSystem_Zup, RWMesh_NameFormat
    from OCP.TCollection import TCollection_AsciiString
    from OCP.TopAbs import TopAbs_FACE, TopAbs_SOLID

    doc, tool = load(source)
    dropped = 0 if surfaces else drop_loose_surfaces(tool)
    roots = label_list()
    tool.GetFreeShapes(roots)
    shapes = [tool.GetShape_s(roots.Value(i)) for i in range(1, roots.Length() + 1)]
    shapes = [s for s in shapes if next(explore(s, TopAbs_FACE), None) is not None]
    if not shapes:
        raise RuntimeError("the STEP file holds no surfaces, only curves or annotations")
    box = Bnd_Box()
    for s in shapes:
        BRepBndLib.AddOptimal_s(s, box, False, False)
        if box.IsVoid():  # a file with triangles instead of surfaces
            BRepBndLib.Add_s(s, box, True)
    if box.IsVoid():
        raise RuntimeError("the STEP file holds no usable geometry")
    lo, hi = box.CornerMin(), box.CornerMax()
    size = [hi.Coord(i) - lo.Coord(i) for i in (1, 2, 3)]
    if not tolerance:  # fine enough for a close-up, without millions of triangles for a large machine
        tolerance = min(0.1, max(0.005, max(size) / 5000))
    notes, worst, samples, solids, faces, bad = [], 0.0, 0, 0, 0, 0
    for s in shapes:
        gap = tolerance
        for _ in range(4):  # the mesher treats the tolerance as a wish: measure, and go finer where it was missed
            BRepMesh_IncrementalMesh(s, gap, False, math.radians(angle), True)
            d, n = deviation(s, tolerance)
            if d <= tolerance * 1.02:
                break
            gap *= max(0.25, 0.8 * tolerance / d)
        worst, samples = max(worst, d), samples + n
        solids += sum(1 for _ in explore(s, TopAbs_SOLID))
        from OCP.BRep import BRep_Tool
        from OCP.TopLoc import TopLoc_Location

        for f in explore(s, TopAbs_FACE):
            faces += 1
            t = BRep_Tool.Triangulation_s(as_face(f), TopLoc_Location())
            bad += t is None or t.NbTriangles() == 0
    if not samples:
        notes.append("the file holds triangles instead of exact surfaces, so its accuracy cannot be measured")
    if worst > tolerance * 1.02:
        notes.append(f"the triangles are up to {worst:.3f} mm off the surface, more than the {tolerance:.3f} mm asked for")
    if bad:
        notes.append(f"{bad} of {faces} faces got no triangles: look for holes")
    if not solids:
        notes.append("the file holds surfaces but no solid: the model may be open")

    writer = RWGltf_CafWriter(TCollection_AsciiString(target), True)
    writer.SetMergeFaces(True)
    writer.SetNodeNameFormat(RWMesh_NameFormat.RWMesh_NameFormat_InstanceOrProduct)
    writer.SetMeshNameFormat(RWMesh_NameFormat.RWMesh_NameFormat_Product)
    c = writer.ChangeCoordinateSystemConverter()
    c.SetInputLengthUnit(0.001)
    c.SetInputCoordinateSystem(RWMesh_CoordinateSystem_Zup)
    c.SetOutputLengthUnit(1.0)
    c.SetOutputCoordinateSystem(RWMesh_CoordinateSystem_glTF)
    if not writer.Perform(doc, file_info(), Message_ProgressRange()):
        raise RuntimeError("the GLB cannot be written")
    return {**finish_materials(target), "size_mm": [round(v, 4) for v in size], "tolerance_mm": tolerance, "angle_degrees": angle, "solids": solids, "faces": faces,
            "surface_deviation_max_mm": round(worst, 6) if samples else None, "surface_deviation_samples": samples, "left_out_surfaces": dropped, "warnings": notes}


def main():
    p = argparse.ArgumentParser(description="STEP to GLB with names, colours and exact normals")
    p.add_argument("step")
    p.add_argument("glb")
    p.add_argument("--tolerance", type=float, default=0.0, help="largest gap between triangles and surface in mm (default: 1/5000 of the longest side, 0.005 to 0.1)")
    p.add_argument("--angle", type=float, default=12.0, help="largest turn between neighbouring triangles of a curve in degrees")
    p.add_argument("--surfaces", action="store_true", help="also keeps surfaces that belong to no solid; by default they are left out when the file has solids")
    p.add_argument("--report", help="writes the figures as JSON")
    p.add_argument("--strict", action="store_true", help="exit code 3 when something needs a look")
    a = p.parse_args()
    if a.tolerance < 0 or not 1 <= a.angle <= 45:
        p.error("--tolerance must not be negative and --angle must be between 1 and 45")
    try:
        r = convert(a.step, a.glb, a.tolerance, a.angle, a.surfaces)
    except (RuntimeError, OSError) as e:
        print(f"error: {a.step}: {e}", file=sys.stderr)
        return 1
    print(json.dumps(r, ensure_ascii=False))
    if r["left_out_surfaces"]:
        print(f"note: left out {r['left_out_surfaces']} groups of surfaces that belong to no solid; --surfaces keeps them")
    for w in r["warnings"]:
        print("warning: " + w)
    if a.report:
        with open(a.report, "w", encoding="utf-8") as f:
            json.dump(r, f, ensure_ascii=False, indent=2)
    return 3 if a.strict and r["warnings"] else 0


if __name__ == "__main__":
    sys.exit(main())
